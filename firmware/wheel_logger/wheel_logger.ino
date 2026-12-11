// wheel_logger.ino — raw data logger for the measuring-wheel prototype
//
// Board:   Adafruit Feather ESP32-S3, 8 MB flash, no PSRAM (#5323), Arduino-ESP32 core 3.x
// Wing:    Adafruit Adalogger FeatherWing (#2922): microSD on SPI2, PCF8523 RTC on I2C
// IMU:     ISM330DHCX breakout (#4502) on SPI3, FIFO + hardware timestamps, 833 Hz
// Encoder: MT6701, 24-bit SSI, bit-banged, 1 kHz
// Library: NimBLE-Arduino 2.x (Library Manager: "NimBLE-Arduino" by h2zero)
//
// Data path: core 1 runs the sensor task (encoder every 1 ms, IMU FIFO every 5 ms, clock sync every
// 100 ms) and pushes records into a 128 KB RAM ring buffer. Core 0 runs the writer (32 KB chunks to SD)
// and BLE. SD stalls only make the ring fill up for a moment; the sensors never wait for the card.
// Record format: tools/wheel_log.py (keep both in sync).
//
// Controls
//   Button D12: long press (1 s) = start/stop logging; short press = mark (at rest).
//   BLE "WheelLogger" service, control characteristic, one ASCII command per write:
//     S start, X stop, M mark, H hub mode, F frame mode, Tnnnnnnnnnn set RTC (unix seconds)
//   Status characteristic (read/notify, 1 Hz): e.g. "LOG HUB SD:OK IMU:OK MAG:OK t=12s ovf=0"
//   Serial (115200) accepts the same commands.
// LED: blue idle, green logging, red error (SD/IMU/encoder), white flash on mark.

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <atomic>
#include "driver/gpio.h"
#include "esp_timer.h"

// ------------------------------------------------------------------ pins (Feather ESP32-S3)
constexpr int PIN_SD_CS = 10;                                   // Adalogger default
constexpr int PIN_IMU_SCK = 18, PIN_IMU_SDI = 17, PIN_IMU_SDO = 16, PIN_IMU_CS = 8;   // A0 A1 A2 A5
constexpr int PIN_IMU_INT1 = 14;                                // A4, wired for future use
constexpr gpio_num_t PIN_ENC_CLK = GPIO_NUM_5, PIN_ENC_CSN = GPIO_NUM_6, PIN_ENC_DO = GPIO_NUM_9;
constexpr int PIN_BTN = 12;

// ------------------------------------------------------------------ timing / sizes
constexpr uint32_t ENC_PERIOD_TICKS = 1;          // FreeRTOS tick = 1 ms -> 1 kHz encoder
constexpr uint32_t FIFO_EVERY = 5;                // read IMU FIFO every 5 encoder samples
constexpr uint32_t SYNC_EVERY = 100;              // IMU/ESP clock sync every 100 ms
constexpr uint32_t STAT_EVERY = 1000;
constexpr size_t RING_BYTES = 128 * 1024;
constexpr size_t CHUNK = 32 * 1024;
constexpr uint16_t ODR_HZ = 833, GYRO_FS = 2000, ENC_HZ = 1000;
constexpr uint8_t ACC_FS = 4;

// ------------------------------------------------------------------ records (little-endian, packed)
enum : uint8_t { REC_HDR = 0xA0, REC_FIFO = 0x01, REC_ENC = 0x02, REC_SYNC = 0x03, REC_MARK = 0x04, REC_STAT = 0x05 };
struct __attribute__((packed)) RecHeader { uint8_t type; char magic[4]; uint16_t version; uint8_t mode; uint16_t odr_hz;
  uint16_t gyro_fs_dps; uint8_t accel_fs_g; uint16_t enc_hz; uint32_t rtc_unix; float ts_lsb_us; };
struct __attribute__((packed)) RecFifoHead { uint8_t type; uint8_t nwords; uint64_t t_us; };
struct __attribute__((packed)) RecEnc { uint8_t type; uint64_t t_us; uint8_t raw[3]; };
struct __attribute__((packed)) RecSync { uint8_t type; uint64_t t_before; uint64_t t_after; uint32_t imu_ts; };
struct __attribute__((packed)) RecMark { uint8_t type; uint64_t t_us; uint8_t source; uint8_t code; };
struct __attribute__((packed)) RecStat { uint8_t type; uint64_t t_us; uint32_t ring_ovf; uint16_t fifo_max;
  uint16_t enc_crc_err; uint16_t enc_zero; uint8_t fifo_ovr; };
static_assert(sizeof(RecHeader) == 23 && sizeof(RecFifoHead) == 10 && sizeof(RecEnc) == 12 &&
              sizeof(RecSync) == 21 && sizeof(RecMark) == 11 && sizeof(RecStat) == 20, "record sizes");

// ------------------------------------------------------------------ single-producer / single-consumer ring
static uint8_t ring[RING_BYTES];
static std::atomic<size_t> rHead{0}, rTail{0};       // producer writes head, consumer advances tail
static uint32_t ringOverflow = 0;
static inline size_t ringUsed() { return rHead.load(std::memory_order_acquire) - rTail.load(std::memory_order_acquire); }
static bool ringPush(const void* p, size_t n) {          // called from the sensor task only
  if (RING_BYTES - ringUsed() < n) { ringOverflow += n; return false; }
  size_t h = rHead.load(std::memory_order_relaxed);
  for (size_t i = 0; i < n; ++i) ring[(h + i) % RING_BYTES] = ((const uint8_t*)p)[i];
  rHead.store(h + n, std::memory_order_release);
  return true;
}

// ------------------------------------------------------------------ shared state
enum State : uint8_t { IDLE, STARTING, RUNNING, STOPPING };
static std::atomic<uint8_t> state{IDLE};
static std::atomic<bool> reqToggle{false};
static std::atomic<uint8_t> modeFlag{0};                  // 0 hub, 1 frame (persisted)
static QueueHandle_t markQ;
static bool sdOk = false, imuOk = false;
static std::atomic<bool> magOk{false};
static uint16_t encCrcErr = 0, encZero = 0, fifoMax = 0;
static uint8_t fifoOvr = 0;
static int64_t logStartUs = 0;
static char fileName[24] = "";
static Preferences prefs;
static SPIClass imuSPI(HSPI);                             // SPI3; global SPI object is SPI2 (SD)

// ------------------------------------------------------------------ LED
static void led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef PIN_NEOPIXEL
  rgbLedWrite(PIN_NEOPIXEL, r, g, b);
#endif
}

// ------------------------------------------------------------------ ISM330DHCX over SPI3
static const SPISettings imuSpi(8000000, MSBFIRST, SPI_MODE3);
static void imuWrite(uint8_t reg, uint8_t v) {
  imuSPI.beginTransaction(imuSpi); digitalWrite(PIN_IMU_CS, LOW);
  imuSPI.transfer(reg & 0x7F); imuSPI.transfer(v);
  digitalWrite(PIN_IMU_CS, HIGH); imuSPI.endTransaction();
}
static void imuRead(uint8_t reg, uint8_t* buf, size_t n) {
  imuSPI.beginTransaction(imuSpi); digitalWrite(PIN_IMU_CS, LOW);
  imuSPI.transfer(reg | 0x80);
  for (size_t i = 0; i < n; ++i) buf[i] = imuSPI.transfer(0);
  digitalWrite(PIN_IMU_CS, HIGH); imuSPI.endTransaction();
}
static uint8_t imuReg(uint8_t reg) { uint8_t v; imuRead(reg, &v, 1); return v; }

static bool imuInit() {
  if (imuReg(0x0F) != 0x6B) return false;               // WHO_AM_I
  imuWrite(0x12, 0x01); delay(20);                       // CTRL3_C: SW_RESET
  imuWrite(0x12, 0x44);                                  // CTRL3_C: BDU, IF_INC
  imuWrite(0x13, 0x04);                                  // CTRL4_C: I2C_disable (SPI only)
  imuWrite(0x10, 0x78);                                  // CTRL1_XL: 833 Hz, +-4 g
  imuWrite(0x11, 0x7C);                                  // CTRL2_G: 833 Hz, +-2000 dps (wheel spins up to ~25 rad/s)
  imuWrite(0x19, 0x20);                                  // CTRL10_C: TIMESTAMP_EN (25 us LSB)
  imuWrite(0x09, 0x77);                                  // FIFO_CTRL3: batch gyro + accel at 833 Hz
  imuWrite(0x0A, 0x00);                                  // FIFO_CTRL4: bypass (cleared until logging starts)
  return true;
}
static void imuFifoStart() {
  imuWrite(0x0A, 0x00);                                  // bypass = flush
  imuWrite(0x0A, 0x76);                                  // timestamp every batch, temperature 52 Hz, continuous
}
static void imuFifoStop() { imuWrite(0x0A, 0x00); }

static void readFifo(int64_t now) {
  uint8_t st[2];
  imuRead(0x3A, st, 2);                                  // FIFO_STATUS1/2
  uint16_t n = st[0] | ((st[1] & 0x03) << 8);
  if (st[1] & 0x48) fifoOvr = 1;                         // FIFO_OVR_IA / FIFO_OVR_LATCHED
  if (n > fifoMax) fifoMax = n;
  while (n) {
    uint8_t k = n > 36 ? 36 : n;
    uint8_t buf[sizeof(RecFifoHead) + 36 * 7];
    RecFifoHead h{REC_FIFO, k, (uint64_t)now};
    memcpy(buf, &h, sizeof h);
    for (uint8_t i = 0; i < k; ++i) imuRead(0x78, buf + sizeof h + 7 * i, 7);   // TAG + 6 data bytes
    if (state == RUNNING) ringPush(buf, sizeof h + 7 * k);
    n -= k;
  }
}

static void syncClocks() {
  uint8_t b[4];
  RecSync s{REC_SYNC};
  s.t_before = esp_timer_get_time();
  imuRead(0x40, b, 4);                                   // TIMESTAMP0..3
  s.t_after = esp_timer_get_time();
  s.imu_ts = b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24);
  ringPush(&s, sizeof s);
}

// ------------------------------------------------------------------ MT6701 SSI (bit-banged)
// CLK idles high. Datasheet is inconsistent on the edge, so we drive CLK low then high and sample DO at
// the end of the high phase: valid whether DO changes on the rising or the falling edge.
static inline uint8_t crc6(uint32_t p18) {
  uint8_t c = 0;
  for (int i = 17; i >= 0; --i) { uint8_t fb = ((p18 >> i) & 1) ^ ((c >> 5) & 1); c = (c << 1) & 0x3F; if (fb) c ^= 0x03; }
  return c;
}
static uint32_t encReadRaw() {
  gpio_set_level(PIN_ENC_CSN, 0);
  esp_rom_delay_us(1);                                   // tL >= 100 ns
  uint32_t v = 0;
  for (int i = 0; i < 24; ++i) {
    gpio_set_level(PIN_ENC_CLK, 0);
    __asm__ __volatile__("nop; nop; nop; nop; nop; nop; nop; nop;");
    gpio_set_level(PIN_ENC_CLK, 1);
    __asm__ __volatile__("nop; nop; nop; nop; nop; nop; nop; nop;");
    v = (v << 1) | gpio_get_level(PIN_ENC_DO);
  }
  gpio_set_level(PIN_ENC_CSN, 1);
  return v;
}
static bool encValid(uint32_t raw) {
  if (raw == 0) { encZero++; return false; }             // stuck-low DO passes CRC: treat as fault
  if (crc6(raw >> 6) != (raw & 0x3F)) { encCrcErr++; return false; }
  return ((raw >> 6) & 0x0B) == 0;                       // no track loss, field not too strong/weak
}

// ------------------------------------------------------------------ RTC (PCF8523, minimal)
static uint8_t bcd2(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t tobcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }
static uint32_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2; int era = (y >= 0 ? y : y - 399) / 400; unsigned yoe = y - era * 400;
  unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1; unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}
static uint32_t rtcNow() {
  Wire.beginTransmission(0x68); Wire.write(0x03);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(0x68, 7) != 7) return 0;
  uint8_t s = bcd2(Wire.read() & 0x7F), mi = bcd2(Wire.read()), h = bcd2(Wire.read() & 0x3F), d = bcd2(Wire.read());
  Wire.read(); uint8_t mo = bcd2(Wire.read() & 0x1F), y = bcd2(Wire.read());
  return daysFromCivil(2000 + y, mo, d) * 86400UL + h * 3600UL + mi * 60UL + s;
}
static void rtcSet(uint32_t t) {
  uint32_t days = t / 86400, sec = t % 86400;
  int z = days + 719468, era = z / 146097; unsigned doe = z - era * 146097;
  unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365; int y = yoe + era * 400;
  unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
  unsigned d = doy - (153 * mp + 2) / 5 + 1, m = mp < 10 ? mp + 3 : mp - 9; y += m <= 2;
  Wire.beginTransmission(0x68); Wire.write(0x02); Wire.write(0x00);   // Control_3: battery switch-over on
  Wire.endTransmission();
  Wire.beginTransmission(0x68); Wire.write(0x03);
  Wire.write(tobcd(sec % 60)); Wire.write(tobcd((sec / 60) % 60)); Wire.write(tobcd(sec / 3600));
  Wire.write(tobcd(d)); Wire.write(0); Wire.write(tobcd(m)); Wire.write(tobcd(y - 2000));
  Wire.endTransmission();
}

// ------------------------------------------------------------------ commands (BLE, serial)
static void command(const char* c, uint8_t source) {
  switch (c[0]) {
    case 'S': if (state == IDLE) reqToggle = true; break;
    case 'X': if (state == RUNNING) reqToggle = true; break;
    case 'M': { uint8_t m = source; xQueueSend(markQ, &m, 0); break; }
    case 'H': if (state == IDLE) { modeFlag = 0; prefs.putUChar("mode", 0); } break;
    case 'F': if (state == IDLE) { modeFlag = 1; prefs.putUChar("mode", 1); } break;
    case 'T': rtcSet(strtoul(c + 1, nullptr, 10)); break;
  }
}

// ------------------------------------------------------------------ BLE peripheral
#define SVC_UUID  "6e1e0001-8a3c-4b6f-9f43-5c2d7a1b0c01"
#define CTL_UUID  "6e1e0002-8a3c-4b6f-9f43-5c2d7a1b0c01"
#define STAT_UUID "6e1e0003-8a3c-4b6f-9f43-5c2d7a1b0c01"
static NimBLECharacteristic* statChr = nullptr;
class CtlCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    std::string v = c->getValue();
    if (!v.empty()) command(v.c_str(), 2);
  }
};
class SrvCb : public NimBLEServerCallbacks {
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override { NimBLEDevice::startAdvertising(); }
};
static void bleInit() {
  NimBLEDevice::init("WheelLogger");
  NimBLEServer* srv = NimBLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  NimBLEService* svc = srv->createService(SVC_UUID);
  svc->createCharacteristic(CTL_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new CtlCb());
  statChr = svc->createCharacteristic(STAT_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  svc->start();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setName("WheelLogger");
  adv->start();
}

// ------------------------------------------------------------------ sensor task (core 1)
static void sensorTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t n = 0, btnDownMs = 0;
  bool btnPrev = false, longDone = false;
  uint32_t magGood = 0;
  for (;;) {
    vTaskDelayUntil(&wake, ENC_PERIOD_TICKS);
    ++n;
    uint8_t st = state;
    // encoder: every tick when logging, every 50 ms otherwise (status only)
    if (st == RUNNING || n % 50 == 0) {
      int64_t t = esp_timer_get_time();
      uint32_t raw = encReadRaw();
      bool ok = encValid(raw);
      magGood = ok ? magGood + 1 : 0;
      magOk = magGood > 10;
      if (st == RUNNING) {
        RecEnc r{REC_ENC, (uint64_t)t, {(uint8_t)(raw >> 16), (uint8_t)(raw >> 8), (uint8_t)raw}};
        ringPush(&r, sizeof r);
      }
    }
    if (st == RUNNING) {
      if (n % FIFO_EVERY == 0) readFifo(esp_timer_get_time());
      if (n % SYNC_EVERY == 0) syncClocks();
      if (n % STAT_EVERY == 0) {
        RecStat s{REC_STAT, (uint64_t)esp_timer_get_time(), ringOverflow, fifoMax, encCrcErr, encZero, fifoOvr};
        ringPush(&s, sizeof s);
        fifoMax = 0;
      }
      uint8_t src;
      while (xQueueReceive(markQ, &src, 0) == pdTRUE) {
        RecMark m{REC_MARK, (uint64_t)esp_timer_get_time(), src, 0};
        ringPush(&m, sizeof m);
        led(60, 60, 60);
      }
    } else {
      uint8_t src;
      while (xQueueReceive(markQ, &src, 0) == pdTRUE) {}
    }
    // button: long press toggles logging, short press marks
    bool down = digitalRead(PIN_BTN) == LOW;
    uint32_t ms = millis();
    if (down && !btnPrev) { btnDownMs = ms; longDone = false; }
    if (down && !longDone && ms - btnDownMs > 1000) { reqToggle = true; longDone = true; }
    if (!down && btnPrev && !longDone && ms - btnDownMs > 30) { uint8_t m = 1; xQueueSend(markQ, &m, 0); }
    btnPrev = down;
    // start / stop handshake with the writer
    if (reqToggle) {
      if (st == IDLE && sdOk && imuOk) { imuFifoStart(); state = STARTING; }
      else if (st == RUNNING) { imuFifoStop(); state = STOPPING; }
      reqToggle = false;
    }
  }
}

// ------------------------------------------------------------------ writer + status (core 0)
static File logFile;
static bool openNext() {
  for (int i = 1; i < 10000; ++i) {
    snprintf(fileName, sizeof fileName, "/RUN%04d.BIN", i);
    if (!SD.exists(fileName)) { logFile = SD.open(fileName, FILE_WRITE); return (bool)logFile; }
  }
  return false;
}
static void writerTask(void*) {
  uint32_t lastFlush = millis(), lastStat = 0, lastWrite = millis();
  for (;;) {
    uint8_t st = state;
    if (st == STARTING) {
      rTail.store(rHead.load());                          // producer is idle: empty the ring
      ringOverflow = encCrcErr = encZero = 0; fifoOvr = 0;
      if (openNext()) {
        RecHeader h{REC_HDR, {'W', 'H', 'L', '1'}, 1, modeFlag.load(), ODR_HZ, GYRO_FS, ACC_FS, ENC_HZ, rtcNow(), 25.0f};
        logFile.write((uint8_t*)&h, sizeof h);
        logStartUs = esp_timer_get_time();
        state = RUNNING;
      } else { sdOk = false; state = IDLE; }
    }
    if (st == RUNNING || st == STOPPING) {
      size_t used = ringUsed();
      if (used >= CHUNK || (used && (st == STOPPING || millis() - lastWrite > 1000))) {
        size_t t = rTail.load(), n = used > CHUNK ? CHUNK : used;
        size_t off = t % RING_BYTES, first = min(n, RING_BYTES - off);
        logFile.write(ring + off, first);
        if (n > first) logFile.write(ring, n - first);
        rTail.store(t + n);
        lastWrite = millis();
      }
      if (millis() - lastFlush > 2000) { logFile.flush(); lastFlush = millis(); }
      if (st == STOPPING && ringUsed() == 0) { logFile.close(); state = IDLE; }
    }
    if (millis() - lastStat > 1000) {                    // status line, LED, BLE notify
      lastStat = millis();
      st = state;
      char s[96];
      snprintf(s, sizeof s, "%s %s SD:%s IMU:%s MAG:%s t=%lus ovf=%lu %s",
               st == IDLE ? "IDLE" : "LOG", modeFlag ? "FRAME" : "HUB", sdOk ? "OK" : "ERR", imuOk ? "OK" : "ERR",
               magOk ? "OK" : "ERR", st == IDLE ? 0UL : (unsigned long)((esp_timer_get_time() - logStartUs) / 1000000),
               (unsigned long)ringOverflow, fileName);
      if (statChr) { statChr->setValue((const uint8_t*)s, strlen(s)); statChr->notify(); }
      Serial.println(s);
      if (!sdOk || !imuOk || !magOk) led(80, 0, 0);
      else if (st == IDLE) led(0, 0, 60);
      else led(0, 60, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
#ifdef NEOPIXEL_POWER
  pinMode(NEOPIXEL_POWER, OUTPUT); digitalWrite(NEOPIXEL_POWER, HIGH);
#endif
#ifdef PIN_I2C_POWER
  pinMode(PIN_I2C_POWER, OUTPUT); digitalWrite(PIN_I2C_POWER, HIGH);   // I2C pull-ups (RTC)
#endif
  led(40, 40, 0);
  pinMode(PIN_BTN, INPUT_PULLUP);
  gpio_reset_pin(PIN_ENC_CLK); gpio_reset_pin(PIN_ENC_CSN); gpio_reset_pin(PIN_ENC_DO);
  gpio_set_direction(PIN_ENC_CLK, GPIO_MODE_OUTPUT); gpio_set_direction(PIN_ENC_CSN, GPIO_MODE_OUTPUT);
  gpio_set_direction(PIN_ENC_DO, GPIO_MODE_INPUT);
  gpio_set_level(PIN_ENC_CLK, 1); gpio_set_level(PIN_ENC_CSN, 1);
  pinMode(PIN_IMU_CS, OUTPUT); digitalWrite(PIN_IMU_CS, HIGH);
  pinMode(PIN_IMU_INT1, INPUT);

  prefs.begin("wheel", false);
  modeFlag = prefs.getUChar("mode", 0);
  Wire.begin();
  SPI.begin();                                           // SPI2: SCK 36, MOSI 35, MISO 37 (Feather defaults)
  sdOk = SD.begin(PIN_SD_CS, SPI, 20000000);
  imuSPI.begin(PIN_IMU_SCK, PIN_IMU_SDO, PIN_IMU_SDI, PIN_IMU_CS);
  imuOk = imuInit();
  markQ = xQueueCreate(16, 1);
  bleInit();
  xTaskCreatePinnedToCore(sensorTask, "sensor", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  xTaskCreatePinnedToCore(writerTask, "writer", 8192, nullptr, 5, nullptr, 0);
}

void loop() {
  static char line[24]; static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (len) { line[len] = 0; command(line, 3); len = 0; } }
    else if (len < sizeof line - 1) line[len++] = c;
  }
  delay(20);
}
