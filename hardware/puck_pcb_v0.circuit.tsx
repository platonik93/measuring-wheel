/**
 * OpenMeasure v0.1 — motion-based measuring puck (Moasure-class)
 * ESP32-S3 (BLE) · 4× ICM-42688-P rotated IMU array · BMP390 · 1S LiPo · USB-C
 *
 * Run:  npm i -g tscircuit && tsci init  → replace index.circuit.tsx → tsci dev
 *
 * FOOTPRINTS: each IC falls back to a same-pad-count placeholder so the netlist
 * and schematic build today. Before layout, resolve every MPN with
 *   tsci search --jlcpcb "<mpn>"
 * and paste the C-number into `jlc` → footprint becomes "jlcpcb:Cxxxx"
 * (real land pattern + 3D model). Re-check pad numbering after each swap.
 */

type Part = { mpn: string; jlc: string; ph: string }
const P = {
  mcu: { mpn: "ESP32-S3-WROOM-1-N8", jlc: "", ph: "soic42" }, // N8: no PSRAM, IO35-37 free
  imu: { mpn: "ICM-42688-P", jlc: "", ph: "soic14" },
  baro: { mpn: "BMP390", jlc: "", ph: "soic10" },
  chg: { mpn: "MCP73831T-2ACI/OT", jlc: "", ph: "sot23_5" },
  ldo: { mpn: "AP2112K-3.3TRG1", jlc: "", ph: "sot23_5" }, // digital + radio rail
  ldoQ: { mpn: "TPS7A2033PDBVR", jlc: "", ph: "sot23_5" }, // quiet sensor rail
  usbc: { mpn: "USB-C 16P receptacle (USB 2.0)", jlc: "", ph: "soic8" },
  tact: { mpn: "SMD tactile 5.1x5.1mm", jlc: "", ph: "soic4" },
  slide: { mpn: "SPDT SMD slide switch", jlc: "", ph: "soic4" },
} satisfies Record<string, Part>
const fp = (p: Part) => (p.jlc ? `jlcpcb:${p.jlc}` : p.ph)

const GND = "net.GND"
const V3 = "net.V3V3" // MCU / radio
const VS = "net.V3V3_SNS" // IMUs + baro only — isolated from radio bursts

const Cap = (p: { name: string; c: string; a: string; b?: string; x: number; y: number; fp?: string }) => (
  <capacitor name={p.name} capacitance={p.c} footprint={p.fp ?? "0402"} pcbX={p.x} pcbY={p.y}
    connections={{ pin1: p.a, pin2: p.b ?? GND }} />
)
const Res = (p: { name: string; r: string; a: string; b: string; x: number; y: number }) => (
  <resistor name={p.name} resistance={p.r} footprint="0402" pcbX={p.x} pcbY={p.y}
    connections={{ pin1: p.a, pin2: p.b }} />
)

/* ---------- IMU array: 4 parts, rotated 0/90/180/270 ----------
 * Averaging N=4 cuts white noise ~2×; rotation makes axis-misalignment and
 * some bias terms partially cancel, and gives per-sensor fault detection.
 * All share one CLKIN (32.768 kHz) so ODRs stay phase-locked. */
const Imu = ({ i, x, y, rot }: { i: number; x: number; y: number; rot: number }) => (
  <group name={`IMU${i}`} pcbX={x} pcbY={y}>
    <chip name={`U1${i}`} manufacturerPartNumber={P.imu.mpn} footprint={fp(P.imu)} pcbRotation={rot}
      pinLabels={{
        pin1: "SDO", pin2: "RESV2", pin3: "RESV3", pin4: "INT1", pin5: "VDDIO",
        pin6: "GND", pin7: "RESV7", pin8: "VDD", pin9: "CLKIN", pin10: "RESV10",
        pin11: "RESV11", pin12: "CS", pin13: "SCLK", pin14: "SDI",
      }}
      // TODO: RESV pins — tie per datasheet pin table (some must go to GND)
      connections={{
        SDO: "net.MISO", SDI: "net.MOSI", SCLK: "net.SCLK",
        CS: `net.CS_IMU${i}`, INT1: `net.INT_IMU${i}`, CLKIN: "net.IMU_CLK",
        VDD: VS, VDDIO: VS, GND,
      }} />
    <Cap name={`C1${i}0`} c="100nF" a={VS} x={-1.5} y={-6} />
    <Cap name={`C1${i}1`} c="100nF" a={VS} x={1.5} y={-6} />
  </group>
)

const outline = Array.from({ length: 72 }, (_, k) => {
  const t = (2 * Math.PI * k) / 72
  return { x: 38 * Math.cos(t), y: 38 * Math.sin(t) } // Ø76 mm puck
})

export default () => (
  <board outline={outline}>
    {/* ---------------- MCU ---------------- */}
    <chip name="U1" manufacturerPartNumber={P.mcu.mpn} footprint={fp(P.mcu)} pcbX={0} pcbY={21}
      pinLabels={{
        pin1: "GND1", pin2: "V3V3", pin3: "EN", pin4: "IO4", pin5: "IO5", pin6: "IO6", pin7: "IO7",
        pin8: "IO15", pin9: "IO16", pin10: "IO17", pin11: "IO18", pin12: "IO8", pin13: "IO19",
        pin14: "IO20", pin15: "IO3", pin16: "IO46", pin17: "IO9", pin18: "IO10", pin19: "IO11",
        pin20: "IO12", pin21: "IO13", pin22: "IO14", pin23: "IO21", pin24: "IO47", pin25: "IO48",
        pin26: "IO45", pin27: "IO0", pin28: "IO35", pin29: "IO36", pin30: "IO37", pin31: "IO38",
        pin32: "IO39", pin33: "IO40", pin34: "IO41", pin35: "IO42", pin36: "RXD0", pin37: "TXD0",
        pin38: "IO2", pin39: "IO1", pin40: "GND2", pin41: "EPAD",
      }}
      connections={{
        GND1: GND, GND2: GND, EPAD: GND, V3V3: V3, EN: "net.EN",
        // SPI on FSPI IO-MUX pins (no GPIO matrix delay) — IMU bus runs at 24 MHz
        IO12: "net.SCLK", IO11: "net.MOSI", IO13: "net.MISO",
        IO10: "net.CS_IMU1", IO9: "net.CS_IMU2", IO14: "net.CS_IMU3", IO21: "net.CS_IMU4",
        IO47: "net.CS_BARO", IO48: "net.INT_BARO",
        IO4: "net.INT_IMU1", IO5: "net.INT_IMU2", IO6: "net.INT_IMU3", IO7: "net.INT_IMU4",
        IO15: "net.IMU_CLK", // LEDC → 32.768 kHz shared IMU clock
        IO16: "net.BTN", IO0: "net.BOOT", IO17: "net.LED",
        IO1: "net.VBAT_SENSE", IO2: "net.CHG_STAT",
        IO19: "net.USB_DN", IO20: "net.USB_DP",
      }} />
    <Cap name="C1" c="10uF" fp="0603" a={V3} x={-12} y={30} />
    <Cap name="C2" c="100nF" a={V3} x={-12} y={27} />
    <Res name="R1" r="10k" a={V3} b="net.EN" x={13} y={14} />
    <Cap name="C3" c="1uF" a="net.EN" x={13} y={11} />

    {/* ---------------- Sensors (centre of puck) ---------------- */}
    <Imu i={1} x={-6} y={4} rot={0} />
    <Imu i={2} x={6} y={4} rot={90} />
    <Imu i={3} x={6} y={-8} rot={180} />
    <Imu i={4} x={-6} y={-8} rot={270} />
    <Cap name="C4" c="10uF" fp="0603" a={VS} x={0} y={-14} />

    {/* Barometer: relative height / elevation aid. Needs a vent hole + foam, away from MCU heat */}
    <chip name="U2" manufacturerPartNumber={P.baro.mpn} footprint={fp(P.baro)} pcbX={19} pcbY={-2}
      pinLabels={{
        pin1: "VDDIO", pin2: "SCK", pin3: "VSS1", pin4: "SDI", pin5: "SDO",
        pin6: "CSB", pin7: "INT", pin8: "VSS2", pin9: "VSS3", pin10: "VDD",
      }}
      connections={{
        VDDIO: VS, VDD: VS, VSS1: GND, VSS2: GND, VSS3: GND,
        SCK: "net.SCLK", SDI: "net.MOSI", SDO: "net.MISO", CSB: "net.CS_BARO", INT: "net.INT_BARO",
      }} />
    <Cap name="C5" c="100nF" a={VS} x={19} y={3} />

    {/* ---------------- Power ---------------- */}
    {/* USB-C sink: 5.1k Rd on CC1/CC2 */}
    <chip name="J1" manufacturerPartNumber={P.usbc.mpn} footprint={fp(P.usbc)} pcbX={0} pcbY={-31}
      pinLabels={{ pin1: "VBUS", pin2: "GND", pin3: "CC1", pin4: "CC2", pin5: "DP", pin6: "DN", pin7: "SHIELD" }}
      connections={{ VBUS: "net.VBUS", GND, SHIELD: GND, CC1: "net.CC1", CC2: "net.CC2", DP: "net.USB_DP", DN: "net.USB_DN" }} />
    <Res name="R2" r="5.1k" a="net.CC1" b={GND} x={-6} y={-28} />
    <Res name="R3" r="5.1k" a="net.CC2" b={GND} x={6} y={-28} />
    <Cap name="C6" c="4.7uF" fp="0603" a="net.VBUS" x={0} y={-25} />

    {/* 1S Li-ion charger, 500 mA (Rprog 2k) */}
    <chip name="U3" manufacturerPartNumber={P.chg.mpn} footprint={fp(P.chg)} pcbX={-10} pcbY={-20}
      pinLabels={{ pin1: "STAT", pin2: "VSS", pin3: "VBAT", pin4: "VDD", pin5: "PROG" }}
      connections={{ STAT: "net.CHG_STAT", VSS: GND, VBAT: "net.VBAT", VDD: "net.VBUS", PROG: "net.PROG" }} />
    <Res name="R4" r="2k" a="net.PROG" b={GND} x={-10} y={-24} />
    <Res name="R5" r="10k" a="net.CHG_STAT" b={V3} x={-14} y={-24} />
    <Cap name="C7" c="4.7uF" fp="0603" a="net.VBUS" x={-14} y={-17} />
    <Cap name="C8" c="4.7uF" fp="0603" a="net.VBAT" x={-6} y={-17} />

    {/* Battery (JST-PH 2mm) + power switch */}
    <pinheader name="J2" pinCount={2} pitch="2mm" pcbX={-25} pcbY={-12} />
    <trace from=".J2 > .pin1" to="net.VBAT" />
    <trace from=".J2 > .pin2" to={GND} />
    <chip name="SW3" manufacturerPartNumber={P.slide.mpn} footprint={fp(P.slide)} pcbX={25} pcbY={-12}
      pinLabels={{ pin1: "A", pin2: "COM", pin3: "B" }}
      connections={{ A: "net.VBAT", COM: "net.VSYS" }} />

    {/* Two LDOs off VSYS: noisy digital rail vs. quiet sensor rail */}
    <chip name="U4" manufacturerPartNumber={P.ldo.mpn} footprint={fp(P.ldo)} pcbX={10} pcbY={-20}
      pinLabels={{ pin1: "VIN", pin2: "GND", pin3: "EN", pin4: "NC", pin5: "VOUT" }}
      connections={{ VIN: "net.VSYS", EN: "net.VSYS", GND, VOUT: V3 }} />
    <Cap name="C9" c="1uF" a="net.VSYS" x={6} y={-17} />
    <Cap name="C10" c="10uF" fp="0603" a={V3} x={14} y={-17} />

    {/* TPS7A20 DBV pinout assumed IN/GND/EN/NC/OUT — verify on import */}
    <chip name="U5" manufacturerPartNumber={P.ldoQ.mpn} footprint={fp(P.ldoQ)} pcbX={-19} pcbY={-2}
      pinLabels={{ pin1: "VIN", pin2: "GND", pin3: "EN", pin4: "NC", pin5: "VOUT" }}
      connections={{ VIN: "net.VSYS", EN: "net.VSYS", GND, VOUT: VS }} />
    <Cap name="C11" c="1uF" a="net.VSYS" x={-19} y={3} />
    <Cap name="C12" c="1uF" a={VS} x={-19} y={-7} />

    {/* Battery sense on VSYS (no drain when switched off), 1M/1M → ADC1_CH0 */}
    <Res name="R6" r="1M" a="net.VSYS" b="net.VBAT_SENSE" x={17} y={-24} />
    <Res name="R7" r="1M" a="net.VBAT_SENSE" b={GND} x={20} y={-24} />
    <Cap name="C13" c="100nF" a="net.VBAT_SENSE" x={23} y={-24} />

    {/* ---------------- UI ---------------- */}
    <chip name="SW1" manufacturerPartNumber={P.tact.mpn} footprint={fp(P.tact)} pcbX={-25} pcbY={8}
      pinLabels={{ pin1: "A1", pin2: "A2", pin3: "B1", pin4: "B2" }}
      connections={{ A1: "net.BTN", A2: "net.BTN", B1: GND, B2: GND }} />
    <chip name="SW2" manufacturerPartNumber={P.tact.mpn} footprint={fp(P.tact)} pcbX={25} pcbY={8}
      pinLabels={{ pin1: "A1", pin2: "A2", pin3: "B1", pin4: "B2" }}
      connections={{ A1: "net.BOOT", A2: "net.BOOT", B1: GND, B2: GND }} />
    <Res name="R8" r="1k" a="net.LED" b="net.LED_A" x={-15} y={15} />
    <led name="D1" color="green" footprint="0603" pcbX={-15} pcbY={12} />
    <trace from=".D1 > .anode" to="net.LED_A" />
    <trace from=".D1 > .cathode" to={GND} />

    {[45, 135, 225, 315].map((a) => (
      <hole key={a} diameter="3.2mm" pcbX={31 * Math.cos((a * Math.PI) / 180)} pcbY={31 * Math.sin((a * Math.PI) / 180)} />
    ))}
  </board>
)
