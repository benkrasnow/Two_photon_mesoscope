/*
  Two-Photon Macroscope firmware  -  Teensy 3.2  (Arduino IDE 2 + Teensyduino)

  Board settings:  Tools > Board > Teensy 3.2 / 3.1,  USB Type: Serial,
                   CPU Speed: 72 MHz (default; 96 MHz also works - timing is derived from F_CPU)

  Hardware
    - XY2-100 galvo:  CLOCK, SYNC, X, Y, each as a differential pair made from two Teensy
                      GPIOs (one true, one inverted), 330 ohm series resistor on every pin.
                      (STATUS return line is not used.)
    - Laser blanking: one digital output
    - Z stage:        STEP / DIR (+ optional ENABLE) to a stepper driver
    - PMT input(s):   Teensy ADC (16-bit hardware, 0..3.3 V -  NEVER exceed 3.3 V on the pin)

  Resources used by the scan: FTM1, FTM2, DMA channels 1-3, ADC0 (the Z stage uses PIT0 via IntervalTimer).

  Host link:  binary framed packets over USB serial; see PROTOCOL.md.
*/

#include <Arduino.h>
#include <IntervalTimer.h>
#include <initializer_list>
#include <DMAChannel.h>          // only for the TCD register layout; the channels are programmed directly

#define FW_VERSION_MAJOR   0
#define FW_VERSION_MINOR   3
#define PROTOCOL_VERSION   1

// ============================================================================
//  PIN ASSIGNMENTS
// ============================================================================

// ---- XY2-100 galvo (differential pairs, each pin through 330 ohm) ----------
// The eight XY2-100 pins MUST all be on Teensy 3.2 GPIO port D (bits D0..D7) so a whole
// bus state can be written with a single store. Port D pins are:
//     pin 2 = D0, pin 14 = D1, pin 7 = D2, pin 8 = D3, pin 6 = D4, pin 20 = D5, pin 21 = D6, pin 5 = D7
// You may permute the signals among these pins; a static_assert below catches other pins.
#define XY2_CLK_P_PIN      20    // CLOCK +   -> DB15 pin 9
#define XY2_CLK_N_PIN      21    // CLOCK -   -> DB15 pin 1
#define XY2_SYNC_P_PIN     7     // SYNC  +   -> DB15 pin 10
#define XY2_SYNC_N_PIN     8     // SYNC  -   -> DB15 pin 2
#define XY2_X_P_PIN        5     // X (channel 1) +  -> DB15 pin 11
#define XY2_X_N_PIN        6     // X -       -> DB15 pin 3
#define XY2_Y_P_PIN        2     // Y (channel 2) +  -> DB15 pin 12
#define XY2_Y_N_PIN        14    // Y -       -> DB15 pin 4

// ---- Laser blanking --------------------------------------------------------
#define LASER_BLANK_PIN    12
#define BLANK_ACTIVE_LEVEL LOW  // level that BLOCKS the beam (flip if your shutter/AOM is the opposite)

// ---- Z stage ---------------------------------------------------------------
#define Z_STEP_PIN         9
#define Z_DIR_PIN          10
#define Z_ENABLE_PIN       11    // set to -1 if your driver has no enable input
#define Z_ENABLE_ACTIVE_LEVEL LOW   // most drivers (A4988, DRV8825, TB6600...) enable on LOW
#define Z_DIR_POSITIVE_LEVEL  HIGH  // DIR level that moves toward +steps (flip to reverse the axis)
#define Z_STEP_PULSE_US    3     // STEP high time (check your driver's minimum, usually 1-2 us)

// ---- Analog inputs (PMTs) --------------------------------------------------
// Add more channels by appending pins and raising NUM_ADC_CHANNELS.
#define ADC_CH0_PIN        A3    // pin 17 (kept away from the fast galvo lines; pin 14/A0 is used by galvo Y-)
#define ADC_CH0_SC1A       9     // ADC0 channel code for that pin (ADC0_SE9). Used by the DMA-timed scan; for another pin
                                 // take its code from "pin2sc1a" in the Teensy core analog.c (ADC0 pins only, no +128 flag)
// #define ADC_CH1_PIN     A2    // pin 16 (or A4 = pin 18)    -> also add ADC_CH1_SC1A (A2 = 8, A4 = 13)
#define NUM_ADC_CHANNELS   1
static const uint8_t ADC_PINS[NUM_ADC_CHANNELS] = { ADC_CH0_PIN /*, ADC_CH1_PIN */ };

// ============================================================================
//  XY2-100 SETTINGS
// ============================================================================
#define XY2_CLOCK_HZ          2000000UL  // spec: 2 MHz
#define XY2_SYNC_HIGH_BITS    19         // SYNC high for this many leading bits of the 20, low for the rest.
                                         // (verify on a scope / against your controller; see notes)
#define XY2_PARITY_DATA_ONLY  0          // 0: even parity over all 19 bits (3 control + 16 data)  [LasIA standard]
                                         // 1: parity over the 16 data bits only (some DIY libraries)
#define XY2_CENTER            0x8000     // mid-scale = galvo centre
#define XY2_INVERT_X          1          // machine-dependent: 1 = send 0xFFFF - x, so host coordinates match the view
#define XY2_INVERT_Y          1          // of the sample (host (0,0) = top-left, X right, Y down). Applied in xy2Send().

// ============================================================================
//  OTHER SETTINGS
// ============================================================================
#define Z_TICK_HZ             20000UL    // motion-profile timer rate; also max step rate = 0.9 * this
#define Z_DEFAULT_MAX_SPS     500UL     // steps / s
#define Z_DEFAULT_ACCEL_SPS2  1000UL    // steps / s^2
#define Z_DEFAULT_LIMIT_MIN   (-2000000L)
#define Z_DEFAULT_LIMIT_MAX   ( 2000000L)
#define STATUS_PERIOD_MS      50
#define ADC_DEFAULT_AVERAGES  4
#define ADC_MAX_STREAM_HZ     5000
#define SCAN_MAX_DIM          4096       // max pixels per axis
#define SCAN_PKT_VALUES       240        // ADC values per SCAN_DATA packet (480 bytes)
#define SCAN_FLUSH_MS         30         // send a partial packet if this long has passed (smooth live display)

// Defined here (not next to the scan engine) so the Arduino-generated prototypes can see it.
struct ScanCfg {
  uint8_t  pattern, chmask, flags, nch;       // flags bit0: AUTO_BLANK (beam open for the whole scan, blocked before and after)
  uint16_t x0, y0, x1, y1, nx, ny;
  uint32_t dwellUs, lineSettleUs, startSettleUs;
};
struct ScanPlan {                               // hardware timing derived from a ScanCfg (bus ticks unless noted)
  uint32_t nfast, nslow;                        // pixels per line / number of lines
  uint32_t dwellT, M, Q, Ps;                    // pixel period; ADC samples per channel per pixel; triggers per pixel; trigger period
  uint32_t settleS, settleT, rampS, rampT;      // line settle (triggers, ticks); ramp length (triggers, ticks)
  uint32_t totalS;                              // ADC triggers in the whole scan
};

// ============================================================================
//  XY2-100 TRANSMITTER (bit-banged, all 8 pins in one GPIOD write)
// ============================================================================
constexpr int portDBit(int pin) {
  return pin == 2 ? 0 : pin == 14 ? 1 : pin == 7 ? 2 : pin == 8 ? 3 :
         pin == 6 ? 4 : pin == 20 ? 5 : pin == 21 ? 6 : pin == 5 ? 7 : -1;
}
static_assert(portDBit(XY2_CLK_P_PIN)  >= 0 && portDBit(XY2_CLK_N_PIN)  >= 0 &&
              portDBit(XY2_SYNC_P_PIN) >= 0 && portDBit(XY2_SYNC_N_PIN) >= 0 &&
              portDBit(XY2_X_P_PIN)    >= 0 && portDBit(XY2_X_N_PIN)    >= 0 &&
              portDBit(XY2_Y_P_PIN)    >= 0 && portDBit(XY2_Y_N_PIN)    >= 0,
              "All XY2-100 pins must be Teensy 3.2 port D pins: 2,14,7,8,6,20,21,5");

#define PD(pin) (1u << portDBit(pin))
static const uint32_t M_CLK_P = PD(XY2_CLK_P_PIN),   M_CLK_N = PD(XY2_CLK_N_PIN);
static const uint32_t M_SYN_P = PD(XY2_SYNC_P_PIN),  M_SYN_N = PD(XY2_SYNC_N_PIN);
static const uint32_t M_X_P   = PD(XY2_X_P_PIN),     M_X_N   = PD(XY2_X_N_PIN);
static const uint32_t M_Y_P   = PD(XY2_Y_P_PIN),     M_Y_N   = PD(XY2_Y_N_PIN);
static const uint32_t XY2_MASK = M_CLK_P | M_CLK_N | M_SYN_P | M_SYN_N | M_X_P | M_X_N | M_Y_P | M_Y_N;

static inline uint32_t xy2Pack(bool clk, bool sync, bool xb, bool yb) {
  return (clk ? M_CLK_P : M_CLK_N) | (sync ? M_SYN_P : M_SYN_N) |
         (xb  ? M_X_P   : M_X_N)   | (yb   ? M_Y_P   : M_Y_N);
}

// 20-bit frame: [3 control bits = 001][16 data bits, MSB first][1 parity bit]
static inline uint32_t xy2Word(uint16_t d) {
  uint32_t w = (1u << 17) | ((uint32_t)d << 1);
#if XY2_PARITY_DATA_ONLY
  uint32_t p = __builtin_parity(d);
#else
  uint32_t p = __builtin_parity(w);   // makes total number of 1s even
#endif
  return w | p;
}

static uint16_t galvoX = XY2_CENTER, galvoY = XY2_CENTER;
static uint16_t xyFrameX10 = 105;   // measured duration of one xy2Send(), in 0.1 us (updated in xy2Begin)
static uint16_t adcConvX10 = 250;   // measured duration of one analogRead(), in 0.1 us (updated in adcBegin)

// Timing: the bus idles with CLOCK high, SYNC low. Each bit slot is 1/XY2_CLOCK_HZ long:
// new data (and SYNC) are presented together with CLOCK high, CLOCK falls half-way through
// (the receiver samples on the falling edge), and rises again at the start of the next slot.
static void xy2Send(uint16_t x, uint16_t y) {
  const uint32_t wx = xy2Word(XY2_INVERT_X ? (uint16_t)(0xFFFF - x) : x);
  const uint32_t wy = xy2Word(XY2_INVERT_Y ? (uint16_t)(0xFFFF - y) : y);
  uint32_t hi[20], lo[20];
  for (int i = 0; i < 20; i++) {
    bool bx = (wx >> (19 - i)) & 1, by = (wy >> (19 - i)) & 1, s = (i < XY2_SYNC_HIGH_BITS);
    hi[i] = xy2Pack(true,  s, bx, by);
    lo[i] = xy2Pack(false, s, bx, by);
  }
  const uint32_t idle = xy2Pack(true, false, false, false);
  const uint32_t half = F_CPU / (2UL * XY2_CLOCK_HZ);   // CPU cycles per half clock period

  noInterrupts();
  const uint32_t base = GPIOD_PDOR & ~XY2_MASK;
  uint32_t t = ARM_DWT_CYCCNT;
  for (int i = 0; i < 20; i++) {
    GPIOD_PDOR = base | hi[i];
    t += half;  while ((int32_t)(ARM_DWT_CYCCNT - t) < 0) {}
    GPIOD_PDOR = base | lo[i];
    t += half;  while ((int32_t)(ARM_DWT_CYCCNT - t) < 0) {}
  }
  GPIOD_PDOR = base | idle;
  interrupts();
  galvoX = x; galvoY = y;
}

static void xy2Begin() {
  const int pins[8] = { XY2_CLK_P_PIN, XY2_CLK_N_PIN, XY2_SYNC_P_PIN, XY2_SYNC_N_PIN,
                        XY2_X_P_PIN, XY2_X_N_PIN, XY2_Y_P_PIN, XY2_Y_N_PIN };
  for (int i = 0; i < 8; i++) pinMode(pins[i], OUTPUT);
  ARM_DEMCR |= ARM_DEMCR_TRCENA;            // enable CPU cycle counter used for timing
  ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;
  GPIOD_PDOR = (GPIOD_PDOR & ~XY2_MASK) | xy2Pack(true, false, false, false);
  xy2Send(XY2_CENTER, XY2_CENTER);
  uint32_t t0 = ARM_DWT_CYCCNT;               // measure how long a whole frame call takes
  xy2Send(XY2_CENTER, XY2_CENTER);
  xyFrameX10 = (uint16_t)(((ARM_DWT_CYCCNT - t0) * 10UL) / (F_CPU / 1000000UL));
}

// ============================================================================
//  LASER BLANKING
// ============================================================================
static bool beamBlocked = true;
static void setBlank(bool blocked) {
  beamBlocked = blocked;
  digitalWrite(LASER_BLANK_PIN, blocked ? BLANK_ACTIVE_LEVEL : !BLANK_ACTIVE_LEVEL);
}

// ============================================================================
//  Z STAGE  (trapezoidal profile, integer phase accumulator, IntervalTimer ISR)
//  Velocity and accel are Q32 fixed point in steps/tick and steps/tick^2.
// ============================================================================
static IntervalTimer zTimer;
static volatile int32_t  zPos = 0, zTarget = 0;
static volatile uint32_t zVel = 0, zAcc = 0;       // current velocity, phase accumulator (Q32)
static volatile int8_t   zDir = 1;
static volatile bool     zMoving = false, zStopReq = false;
static volatile uint32_t zVelMax, zAccel;          // Q32
static uint32_t zMaxSps = Z_DEFAULT_MAX_SPS, zAccelSps2 = Z_DEFAULT_ACCEL_SPS2;
static int32_t  zLimMin = Z_DEFAULT_LIMIT_MIN, zLimMax = Z_DEFAULT_LIMIT_MAX;
static bool     zEnabled = false;

static void zApplyConfig(uint32_t sps, uint32_t acc) {
  const uint32_t spsCap = (Z_TICK_HZ * 9) / 10;
  if (sps < 1) sps = 1;  if (sps > spsCap) sps = spsCap;
  if (acc < 1) acc = 1;
  zMaxSps = sps; zAccelSps2 = acc;
  uint32_t vm = (uint32_t)(((uint64_t)sps << 32) / Z_TICK_HZ);
  uint32_t ac = (uint32_t)(((uint64_t)acc << 32) / ((uint64_t)Z_TICK_HZ * Z_TICK_HZ));
  if (ac < 1) ac = 1;
  noInterrupts(); zVelMax = vm; zAccel = ac; interrupts();
}

static inline uint32_t zStopSteps(uint32_t v) {     // steps needed to decelerate from v to 0
  return (uint32_t)((((uint64_t)v * v) / (2ULL * zAccel)) >> 32);
}

static void zEnable(bool en) {
  zEnabled = en;
#if Z_ENABLE_PIN >= 0
  digitalWrite(Z_ENABLE_PIN, en ? Z_ENABLE_ACTIVE_LEVEL : !Z_ENABLE_ACTIVE_LEVEL);
#endif
}

static void zTick() {
  if (zStopReq) {
    zStopReq = false;
    int32_t sd = (int32_t)zStopSteps(zVel);
    zTarget = zPos + (zDir > 0 ? sd : -sd);
  }
  int32_t rem = zTarget - zPos;

  if (zVel == 0) {
    if (rem == 0) { zMoving = false; return; }
    int8_t d = rem > 0 ? 1 : -1;
    zMoving = true;
    if (d != zDir) {                                  // reverse: set DIR now, start stepping next tick
      zDir = d;
      digitalWriteFast(Z_DIR_PIN, d > 0 ? Z_DIR_POSITIVE_LEVEL : !Z_DIR_POSITIVE_LEVEL);
      zAcc = 0;
      return;
    }
  }

  int32_t ahead = (zDir > 0) ? rem : -rem;            // steps left in the current direction
  if (ahead <= (int32_t)zStopSteps(zVel) + 1) {       // time to decelerate (or must stop to reverse)
    if (ahead > 0) zVel = (zVel > 2 * zAccel) ? zVel - zAccel : zAccel;   // creep so we still arrive
    else           { zVel = (zVel > zAccel) ? zVel - zAccel : 0; if (zVel == 0) return; }
  } else if (zVel < zVelMax) {
    uint32_t nv = zVel + zAccel;  zVel = (nv > zVelMax || nv < zVel) ? zVelMax : nv;
  } else if (zVel > zVelMax) {
    zVel = (zVel - zVelMax > zAccel) ? zVel - zAccel : zVelMax;
  }

  uint32_t prev = zAcc;
  zAcc += zVel;
  if (zAcc < prev) {                                  // carry => emit one step
    digitalWriteFast(Z_STEP_PIN, HIGH);
    uint32_t t = ARM_DWT_CYCCNT, w = (F_CPU / 1000000UL) * Z_STEP_PULSE_US;
    while (ARM_DWT_CYCCNT - t < w) {}
    digitalWriteFast(Z_STEP_PIN, LOW);
    zPos += zDir;
  }
}

static void zBegin() {
  pinMode(Z_STEP_PIN, OUTPUT);  digitalWrite(Z_STEP_PIN, LOW);
  pinMode(Z_DIR_PIN, OUTPUT);   digitalWrite(Z_DIR_PIN, Z_DIR_POSITIVE_LEVEL);
#if Z_ENABLE_PIN >= 0
  pinMode(Z_ENABLE_PIN, OUTPUT);
#endif
  zApplyConfig(Z_DEFAULT_MAX_SPS, Z_DEFAULT_ACCEL_SPS2);
  zEnable(true);
  zTimer.begin(zTick, 1000000.0f / Z_TICK_HZ);
}

static int32_t zClamp(int64_t v) { return v < zLimMin ? zLimMin : v > zLimMax ? zLimMax : (int32_t)v; }

// ============================================================================
//  ADC
// ============================================================================
static uint8_t  adcAverages = ADC_DEFAULT_AVERAGES;
static uint32_t adcStreamPeriodUs = 0, adcStreamLast = 0;

static void adcBegin() {
  analogReadResolution(16);
  analogReadAveraging(adcAverages);
  analogReference(DEFAULT);                // 3.3 V
  for (int i = 0; i < NUM_ADC_CHANNELS; i++) pinMode(ADC_PINS[i], INPUT);
  analogReadAveraging(1);                     // measure the raw single-conversion time (limits scan dwell)
  analogRead(ADC_PINS[0]);                    // first read waits for ADC calibration
  uint32_t t0 = ARM_DWT_CYCCNT;
  for (int i = 0; i < 64; i++) analogRead(ADC_PINS[0]);
  adcConvX10 = (uint16_t)(((ARM_DWT_CYCCNT - t0) / 64UL * 10UL) / (F_CPU / 1000000UL));
  analogReadAveraging(adcAverages);
}

// ============================================================================
//  PACKET LAYER   [A5 5A][type][len u16][payload][crc16 u16]   (little endian)
//  CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len, payload.
// ============================================================================
#define SOF0 0xA5
#define SOF1 0x5A
#define RX_MAX_PAYLOAD 64

enum : uint8_t {   // PC -> MCU
  CMD_PING = 0x01, CMD_GET_INFO = 0x02,
  CMD_BLANK = 0x10, CMD_GALVO_SET = 0x11,
  CMD_ADC_READ = 0x20, CMD_ADC_STREAM = 0x21, CMD_ADC_CONFIG = 0x22,
  CMD_Z_MOVE_REL = 0x30, CMD_Z_MOVE_ABS = 0x31, CMD_Z_STOP = 0x32, CMD_Z_SET_POS = 0x33,
  CMD_Z_CONFIG = 0x34, CMD_Z_ENABLE = 0x35, CMD_Z_JOG = 0x36,
  CMD_SCAN_SETUP = 0x40, CMD_SCAN_START = 0x41, CMD_SCAN_ABORT = 0x42,
  CMD_DEMO = 0x50,
  // 0x43-0x4F, 0x51-0x5F reserved: volume scans etc.
};
enum : uint8_t {   // MCU -> PC
  RSP_PONG = 0x81, RSP_INFO = 0x82, RSP_STATUS = 0x83, RSP_Z_CONFIG = 0x84,
  RSP_ADC_SAMPLE = 0x90,
  RSP_SCAN_DATA = 0xA0, RSP_SCAN_ACK = 0xA1, RSP_SCAN_DONE = 0xA2,
  RSP_ERROR = 0xE0, RSP_TEXT = 0xE1,
};
enum : uint8_t { ERR_LENGTH = 1, ERR_UNKNOWN = 2, ERR_PARAM = 3, ERR_Z_DISABLED = 4, ERR_Z_BUSY = 5,
                 ERR_BUSY = 6, ERR_NOT_READY = 7 };

static uint16_t crc16(uint16_t crc, const uint8_t* p, size_t n) {
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

static void sendPacket(uint8_t type, const uint8_t* payload, uint16_t len) {
  uint8_t buf[5 + 128 + 2];
  if (len > 128) return;
  buf[0] = SOF0; buf[1] = SOF1; buf[2] = type; buf[3] = len & 0xFF; buf[4] = len >> 8;
  if (len) memcpy(buf + 5, payload, len);
  uint16_t c = crc16(0xFFFF, buf + 2, 3 + len);
  buf[5 + len] = c & 0xFF; buf[6 + len] = c >> 8;
  Serial.write(buf, 7 + len);
  Serial.send_now();
}

static void sendError(uint8_t cmd, uint8_t code) { uint8_t p[2] = { cmd, code }; sendPacket(RSP_ERROR, p, 2); }

// little-endian helpers (Cortex-M4 is little endian; memcpy avoids unaligned access issues)
static inline uint16_t rdU16(const uint8_t* p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline uint32_t rdU32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline int32_t  rdI32(const uint8_t* p) { int32_t  v; memcpy(&v, p, 4); return v; }
static inline uint8_t* wrU16(uint8_t* p, uint16_t v) { memcpy(p, &v, 2); return p + 2; }
static inline uint8_t* wrU32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); return p + 4; }
static inline uint8_t* wrI32(uint8_t* p, int32_t  v) { memcpy(p, &v, 4); return p + 4; }

static void sendInfo() {
  uint8_t p[24], *q = p;
  *q++ = PROTOCOL_VERSION; *q++ = FW_VERSION_MAJOR; *q++ = FW_VERSION_MINOR;
  *q++ = NUM_ADC_CHANNELS; *q++ = 16; *q++ = adcAverages;
  q = wrU32(q, Z_TICK_HZ);
  q = wrU32(q, F_CPU);
  q = wrU16(q, RX_MAX_PAYLOAD);
  q = wrU16(q, SCAN_MAX_DIM);
  q = wrU16(q, xyFrameX10);
  q = wrU16(q, adcConvX10);
  sendPacket(RSP_INFO, p, q - p);
}

static void sendZConfig() {
  uint8_t p[16], *q = p;
  q = wrU32(q, zMaxSps); q = wrU32(q, zAccelSps2);
  q = wrI32(q, zLimMin);  q = wrI32(q, zLimMax);
  sendPacket(RSP_Z_CONFIG, p, q - p);
}

enum : uint8_t { DEMO_OFF = 0, DEMO_BBOX = 1, DEMO_PONG = 2, DEMO_BALL = 3 };
static uint8_t demoMode = DEMO_OFF;      // running from loop() through demoPoll(); defined further down

static void sendStatus() {
  uint8_t p[17], *q = p;
  int32_t pos = zPos, tgt = zTarget;
  uint8_t flags = (zMoving ? 1 : 0) | (beamBlocked ? 2 : 0) | (zEnabled ? 4 : 0) |
                  (adcStreamPeriodUs ? 8 : 0) | (pos <= zLimMin ? 16 : 0) | (pos >= zLimMax ? 32 : 0) |
                  (demoMode ? 64 : 0) | (demoMode >= DEMO_PONG ? 128 : 0);
  q = wrU32(q, millis());
  q = wrI32(q, pos); q = wrI32(q, tgt);
  *q++ = flags;
  q = wrU16(q, galvoX); q = wrU16(q, galvoY);
  sendPacket(RSP_STATUS, p, q - p);
}

static void sendAdcSample() {
  uint8_t p[5 + 2 * NUM_ADC_CHANNELS], *q = p;
  uint16_t v[NUM_ADC_CHANNELS];
  uint32_t t = micros();
  for (int i = 0; i < NUM_ADC_CHANNELS; i++) v[i] = analogRead(ADC_PINS[i]);
  q = wrU32(q, t);
  *q++ = NUM_ADC_CHANNELS;
  for (int i = 0; i < NUM_ADC_CHANNELS; i++) q = wrU16(q, v[i]);
  sendPacket(RSP_ADC_SAMPLE, p, q - p);
}

// ---------------------------------------------------------------------------
//  Command handling
// ---------------------------------------------------------------------------
#define NEED_LEN(n) do { if (len != (n)) { sendError(type, ERR_LENGTH); return; } } while (0)

// ---------------------------------------------------------------------------
//  2D SCAN ENGINE
//
//  The host describes a plane once (SCAN_SETUP); the firmware then walks the pixels in a
//  fixed order that both sides compute from the same parameters, streaming one 16-bit value
//  per pixel per selected channel (SCAN_DATA). Nothing but the ADC values is ever sent.
//
//  Pixel order: the "fast" axis is X (pattern bit1 = 0) or Y (bit1 = 1). Pixel k belongs to
//  line = k / nfast, pos = k % nfast. With zigzag (bit0 = 1) odd lines run backwards
//  (pos = nfast-1-pos). X fast: ix = pos, iy = line. Y fast: ix = line, iy = pos.
//  Pixel i of an axis sits at  c0 + (c1 - c0) * i / (n - 1)  (integer maths, exact). On the fast
//  axis the galvo moves continuously and passes through that position at the middle of the pixel's
//  ADC samples; the slow axis is exact per line.
//
//  Timing: the dwell is split into equally spaced ADC conversions (Q = channels x M triggers) and
//  the pixel value is the mean of its M samples per channel. Line settle is rounded up to a whole
//  number of trigger periods. All of it runs from hardware timers; see the DMA/FTM note below.
// ---------------------------------------------------------------------------
static void pollSerial();

// ---------------------------------------------------------------------------
//  Hardware scan timing: DMA + FTM. Nothing in the pixel timing depends on the CPU or on interrupts.
//
//    FTM1 --request--> DMA ch1 (G): one byte per XY2 half-clock from the gRing ring into GPIOD_PDOR
//                      (the eight XY2 pins are exactly port D bits 0-7). The ring holds 64-byte frames:
//                      20 bits x (clock high, clock low) = 40 bytes, then 24 idle bytes. Frames are
//                      streamed back to back for the whole scan (62.5 kHz galvo update rate).
//    FTM2 --request--> DMA ch2 (S): writes the next ADC channel code into ADC0_SC1A, which starts one
//                      conversion (software-trigger mode), exactly every Ps bus ticks.
//    ADC0 COCO ------> DMA ch3 (R): copies each result from ADC0_RA into the aRing ring.
//
//  FTM1 and FTM2 count the same bus clock, so the galvo stream and the ADC samples are phase locked.
//  The FTM channel-0 compare event is the DMA request (as in the OctoWS2811 library). NOTE: pacing DMA
//  from a PIT through the DMAMUX periodic trigger does NOT work on this chip (tested: it free-runs).
//
//  The CPU only (a) keeps the galvo ring filled ahead of the DMA, (b) sums the ADC samples of each
//  pixel and (c) sends USB packets. If it is late the hardware keeps running; the ring depths
//  (about 2 ms of galvo frames, several ms of samples) absorb USB / Z-stage interrupts, and any
//  overrun is counted in SCAN_DONE.late.
//
//  The galvo follows a continuous ramp along the fast axis, updated every galvo frame, so pixel
//  dwell is independent of the galvo update rate. The ramp passes through each pixel position at
//  the centre of that pixel's ADC samples. Slow-axis position steps at line boundaries.
// ---------------------------------------------------------------------------
#define DMA_CH_GALVO      1
#define DMA_CH_ADCSTART   2
#define DMA_CH_ADCRES     3
#define G_RING_BYTES      8192               // power of two; ring is aligned to its size (DMA modulo addressing)
#define G_FRAME_BYTES     64
#define G_DATA_BYTES      40
#define G_RING_FRAMES     (G_RING_BYTES / G_FRAME_BYTES)
#define A_RING_SAMPLES    2048               // power of two
#define OUTQ_VALUES       2048               // power of two; pixel values waiting to be sent over USB
#define BUS_MHZ           (F_BUS / 1000000UL)
static_assert(F_BUS % 1000000UL == 0, "F_BUS must be a whole number of MHz");
static_assert(F_BUS % (2UL * XY2_CLOCK_HZ) == 0, "XY2 half-clock must be a whole number of bus ticks");
static_assert((XY2_MASK & ~0xFFu) == 0, "XY2 pins must be port D bits 0-7 (byte-wide DMA writes)");
#if F_CPU < 96000000
#warning "The DMA-timed scan needs CPU speed 96 MHz (Tools > CPU Speed): at 72 MHz the DMA cannot sustain the 4 MB/s galvo byte stream (measured ~92%), so galvo timing drifts."
#endif
static const uint32_t BYTE_TICKS = F_BUS / (2UL * XY2_CLOCK_HZ);     // bus ticks per XY2 half-clock

#ifndef ADC_CH0_SC1A
#error "define ADC_CH0_SC1A next to ADC_CH0_PIN"
#endif
static const uint32_t ADC_SC1A[NUM_ADC_CHANNELS] = { ADC_CH0_SC1A /*, ADC_CH1_SC1A */ };

static uint8_t  gRing[G_RING_BYTES]   __attribute__((aligned(G_RING_BYTES)));
static uint16_t aRing[A_RING_SAMPLES] __attribute__((aligned(A_RING_SAMPLES * 2)));
static uint16_t outQ[OUTQ_VALUES];
static uint32_t sc1aTab[NUM_ADC_CHANNELS];
static uint8_t  xyHi[8], xyLo[8], xyIdle;                       // XY2 byte for (sync, x bit, y bit)
static volatile uint32_t galvoWraps = 0, adcWraps = 0;           // ring wrap counts (DMA major-loop interrupts)
static uint32_t gBytesLast = 0, aSamplesLast = 0;
typedef DMABaseClass::TCD_t TCD_t;
#define TCD_OF(ch) ((TCD_t*)(0x40009000 + (ch) * 32))

static void galvoWrapIsr() { DMA_CINT = DMA_CH_GALVO;   galvoWraps++; }
static void adcWrapIsr()   { DMA_CINT = DMA_CH_ADCRES;  adcWraps++; }

static void scanHwInit() {
  for (int i = 0; i < 8; i++) {
    const bool s = i & 4, bx = i & 2, by = i & 1;
    xyHi[i] = (uint8_t)xy2Pack(true, s, bx, by);
    xyLo[i] = (uint8_t)xy2Pack(false, s, bx, by);
  }
  xyIdle = (uint8_t)xy2Pack(true, false, false, false);
  for (int f = 0; f < G_RING_FRAMES; f++)                           // the idle tail of every frame never changes
    for (int i = G_DATA_BYTES; i < G_FRAME_BYTES; i++) gRing[f * G_FRAME_BYTES + i] = xyIdle;
  SIM_SCGC7 |= SIM_SCGC7_DMA;
  SIM_SCGC6 |= SIM_SCGC6_DMAMUX;
  DMA_CR = DMA_CR_EMLM | DMA_CR_EDBG;
  static const uint8_t prio[16] = { 12, 15, 14, 13, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0 };   // unique; galvo highest
  for (int ch = 0; ch < 16; ch++) *(volatile uint8_t*)(0x40008100 + (ch ^ 3)) = prio[ch];
  attachInterruptVector(IRQ_DMA_CH1, galvoWrapIsr);
  attachInterruptVector(IRQ_DMA_CH3, adcWrapIsr);
  NVIC_SET_PRIORITY(IRQ_DMA_CH1, 32);  NVIC_ENABLE_IRQ(IRQ_DMA_CH1);
  NVIC_SET_PRIORITY(IRQ_DMA_CH3, 32);  NVIC_ENABLE_IRQ(IRQ_DMA_CH3);
}

// One 64-byte galvo frame for host coordinates (x, y); the inversion is applied here as in xy2Send().
static inline void buildFrame(uint8_t* dst, uint16_t x, uint16_t y) {
  const uint32_t wx = xy2Word(XY2_INVERT_X ? (uint16_t)(0xFFFF - x) : x);
  const uint32_t wy = xy2Word(XY2_INVERT_Y ? (uint16_t)(0xFFFF - y) : y);
  for (int i = 0; i < 20; i++) {
    const int sh = 19 - i;
    const unsigned idx = (i < XY2_SYNC_HIGH_BITS ? 4u : 0u) | (((wx >> sh) & 1u) << 1) | ((wy >> sh) & 1u);
    dst[2 * i]     = xyHi[idx];
    dst[2 * i + 1] = xyLo[idx];
  }
}

// Bytes the galvo DMA has read so far (monotonic; the wrap interrupt may lag the address wrap slightly).
static uint32_t galvoBytesDone() {
  uint32_t w1, w2, off;
  do { w1 = galvoWraps; off = (uint32_t)TCD_OF(DMA_CH_GALVO)->SADDR - (uint32_t)gRing; w2 = galvoWraps; } while (w1 != w2);
  uint32_t t = w1 * G_RING_BYTES + off;
  if (t < gBytesLast) t += G_RING_BYTES;
  return gBytesLast = t;
}
static uint32_t adcSamplesDone() {
  uint32_t w1, w2, off;
  do { w1 = adcWraps; off = ((uint32_t)TCD_OF(DMA_CH_ADCRES)->DADDR - (uint32_t)aRing) >> 1; w2 = adcWraps; } while (w1 != w2);
  uint32_t t = w1 * A_RING_SAMPLES + off;
  if (t < aSamplesLast) t += A_RING_SAMPLES;
  return aSamplesLast = t;
}

// ---- scan geometry / timing plan ----
static ScanCfg scanCfg;
static bool scanValid = false, scanActive = false, scanStartReq = false;
static volatile bool scanAbortReq = false;
static uint16_t scanFrameId = 0;
static uint32_t scanPktStart = 0, outHead = 0, outTail = 0;
static inline uint32_t outFree() { const uint32_t occ = outHead - outTail; return occ >= OUTQ_VALUES ? 0 : OUTQ_VALUES - occ; }

// Smallest ADC trigger period that is safe (bus ticks): the measured conversion time plus 1.5 us. The measurement is of
// analogRead() in a loop; on the board a 5 us trigger period (4.4 us measured) failed while 6 us worked, so keep a margin.
#define ADC_TRIG_MARGIN_X10 15
static uint32_t scanMinTrigTicks() { return ((uint32_t)(adcConvX10 + ADC_TRIG_MARGIN_X10) * BUS_MHZ + 9) / 10; }
static uint32_t scanMinDwellUs(uint8_t nch) { return ((uint32_t)nch * (adcConvX10 + ADC_TRIG_MARGIN_X10) + 9) / 10 + 1; }   // same formula in the web app

// Splits each pixel period into Q = nch*M equally spaced ADC triggers (M samples per channel per pixel).
static bool scanMakePlan(const ScanCfg& c, ScanPlan& p) {
  const bool fastX = !(c.pattern & 2);
  p.nfast = fastX ? c.nx : c.ny;  p.nslow = fastX ? c.ny : c.nx;
  const uint32_t nch = c.nch;
  if (!nch || c.dwellUs > 10000000UL) return false;
  p.dwellT = c.dwellUs * BUS_MHZ;
  const uint32_t minTrig = scanMinTrigTicks();
  uint32_t m = p.dwellT / (nch * minTrig);
  if (m > 65535) m = 65535;
  while (m > 1 && (p.dwellT % (nch * m)) != 0) m--;
  if (m < 1 || (p.dwellT % (nch * m)) != 0) return false;
  p.M = m;  p.Q = nch * m;  p.Ps = p.dwellT / p.Q;
  if (p.Ps > 65535) return false;                                       // FTM2 modulo is 16 bit
  p.settleS = (c.lineSettleUs * BUS_MHZ + p.Ps - 1) / p.Ps;
  p.settleT = p.settleS * p.Ps;
  const uint64_t rampS = (uint64_t)p.nfast * p.Q, rampT = rampS * p.Ps;
  if (rampT + p.settleT > 0x7FFFFFFFULL) return false;                  // line longer than ~30-60 s
  const uint64_t tot = (uint64_t)p.nslow * rampS + (uint64_t)(p.nslow - 1) * p.settleS;
  if (tot > 0xFFFFFFFFULL) return false;
  p.rampS = (uint32_t)rampS;  p.rampT = (uint32_t)rampT;  p.totalS = (uint32_t)tot;
  return true;
}

static uint32_t scanEstimateUs(const ScanCfg& c, const ScanPlan& p) {
  uint64_t t = (uint64_t)c.nx * c.ny * c.dwellUs + c.startSettleUs + (uint64_t)(p.nslow - 1) * (p.settleT / BUS_MHZ);
  return t > 0xFFFFFFFFULL ? 0xFFFFFFFFUL : (uint32_t)t;
}

static void scanHousekeep() {                   // called between lines / while waiting
  if (Serial.available()) pollSerial();
  if (!Serial) scanAbortReq = true;             // host went away
}

static bool scanWaitUs(uint32_t us) {           // returns true if aborted
  uint32_t t0 = micros();
  while ((uint32_t)(micros() - t0) < us) { scanHousekeep(); if (scanAbortReq) return true; }
  return scanAbortReq;
}

// ---- USB output ----
static bool sendScanPacket(bool force) {
  static uint8_t pkt[7 + 6 + 2 * SCAN_PKT_VALUES];
  const uint32_t nch = scanCfg.nch, avail = outHead - outTail, maxv = (SCAN_PKT_VALUES / nch) * nch;
  const uint32_t n = avail >= maxv ? maxv : avail - avail % nch;
  if (!n) return false;
  const uint16_t len = 6 + 2 * n;
  // Teensy's availableForWrite() never reports more than one 64-byte USB buffer, so "a buffer is free" is the
  // best non-blocking test; a long packet may still wait briefly for the host to drain earlier ones.
  if (!force && Serial.availableForWrite() < 64) return false;
  pkt[0] = SOF0; pkt[1] = SOF1; pkt[2] = RSP_SCAN_DATA; pkt[3] = len & 0xFF; pkt[4] = len >> 8;
  wrU16(pkt + 5, scanFrameId);
  wrU32(pkt + 7, scanPktStart);
  for (uint32_t i = 0; i < n; i++) wrU16(pkt + 11 + 2 * i, outQ[(outTail + i) & (OUTQ_VALUES - 1)]);
  const uint16_t c = crc16(0xFFFF, pkt + 2, 3 + len);
  pkt[5 + len] = c & 0xFF; pkt[6 + len] = c >> 8;
  Serial.write(pkt, 7 + len);
  Serial.send_now();
  scanPktStart += n / nch;
  outTail += n;
  return true;
}

// Stops the ADC chain, then stops the galvo stream on a frame boundary (inside the 6 us idle gap) so the
// galvo never sees a truncated frame.
static void scanHwStop() {
  FTM2_SC = 0; FTM2_C0SC = 0;
  DMA_CERQ = DMA_CH_ADCSTART;
  delayMicroseconds(20);                                       // let a conversion in flight finish
  DMA_CERQ = DMA_CH_ADCRES;
  ADC0_SC2 &= ~ADC_SC2_DMAEN;
  (void)ADC0_RA;
  DMAMUX0_CHCFG2 = 0; DMAMUX0_CHCFG3 = 0;

  noInterrupts();
  const uint32_t t0 = ARM_DWT_CYCCNT, lim = (F_CPU / 1000000UL) * 40;
  for (;;) {
    const uint32_t off = (uint32_t)TCD_OF(DMA_CH_GALVO)->SADDR & (G_FRAME_BYTES - 1);
    if (off >= G_DATA_BYTES + 4 && off < G_FRAME_BYTES - 4) break;
    if (ARM_DWT_CYCCNT - t0 > lim) break;
  }
  FTM1_SC = 0; FTM1_C0SC = 0;
  DMA_CERQ = DMA_CH_GALVO;
  GPIOD_PDOR = (GPIOD_PDOR & ~XY2_MASK) | xy2Pack(true, false, false, false);
  interrupts();
  DMAMUX0_CHCFG1 = 0;
  DMA_CINT = DMA_CINT_CAIR;
  DMA_CDNE = DMA_CDNE_CADN;
}

// Sent as TEXT packets when a scan stalls: enough hardware state to see which stage stopped.
// Each line is "name=hexvalue" pairs (no snprintf: it would pull in newlib stdio).
static void dbgLine(std::initializer_list<const char*> names, std::initializer_list<uint32_t> vals) {
  char b[120]; int n = 0;
  auto nm = names.begin(); auto v = vals.begin();
  for (; nm != names.end() && v != vals.end(); ++nm, ++v) {
    for (const char* q = *nm; *q && n < 100; q++) b[n++] = *q;
    b[n++] = '=';
    for (int sh = 28, started = 0; sh >= 0; sh -= 4) {
      const int d = (*v >> sh) & 15;
      if (d || started || sh == 0) { b[n++] = "0123456789abcdef"[d]; started = 1; }
    }
    b[n++] = ' ';
  }
  sendPacket(RSP_TEXT, (const uint8_t*)b, n);
}
static void scanDebugDump() {
  dbgLine({"ES", "ERQ", "INT", "MUX1", "MUX2", "MUX3"}, {DMA_ES, DMA_ERQ, DMA_INT, DMAMUX0_CHCFG1, DMAMUX0_CHCFG2, DMAMUX0_CHCFG3});
  for (int ch = 1; ch <= 3; ch++) {
    TCD_t* d = TCD_OF(ch);
    dbgLine({"ch", "SADDR", "DADDR", "CITER", "CSR", "BITER"}, {(uint32_t)ch, (uint32_t)d->SADDR, (uint32_t)d->DADDR, d->CITER, d->CSR, d->BITER});
  }
  dbgLine({"FTM1sc", "cnt", "mod", "c0sc", "c0v"}, {FTM1_SC, FTM1_CNT, FTM1_MOD, FTM1_C0SC, FTM1_C0V});
  dbgLine({"FTM2sc", "cnt", "mod", "c0sc", "c0v"}, {FTM2_SC, FTM2_CNT, FTM2_MOD, FTM2_C0SC, FTM2_C0V});
  dbgLine({"SC1A", "SC2", "SC3", "CFG1", "CFG2", "RA"}, {ADC0_SC1A, ADC0_SC2, ADC0_SC3, ADC0_CFG1, ADC0_CFG2, ADC0_RA});
  dbgLine({"galvoWraps", "adcWraps", "samplesDone"}, {galvoWraps, adcWraps, adcSamplesDone()});
}

static void runScan() {
  const ScanCfg& c = scanCfg;
  ScanPlan P;
  if (!scanMakePlan(c, P)) {                      // (the core leaves FTM1/FTM2 running for PWM; the scan takes them over)
    sendError(CMD_SCAN_START, ERR_PARAM);
    return;
  }
  const bool fastX = !(c.pattern & 2), zig = c.pattern & 1, autoBlank = c.flags & 1;
  const uint32_t nfast = P.nfast, nslow = P.nslow, nch = c.nch;
  uint8_t nsel = 0;
  for (uint8_t i = 0; i < NUM_ADC_CHANNELS; i++) if (c.chmask & (1 << i)) sc1aTab[nsel++] = ADC_SC1A[i];

  scanActive = true; scanAbortReq = false; scanPktStart = 0; outHead = outTail = 0;
  uint32_t late = 0;
  const uint32_t beginUs = micros();
  analogReadAveraging(1);                       // the CPU averages over the dwell instead
  analogRead(ADC_PINS[0]);                      // let any ADC recalibration finish before timing starts

  // ---- galvo trajectory ----
  const int32_t f0 = fastX ? c.x0 : c.y0, f1 = fastX ? c.x1 : c.y1, s0 = fastX ? c.y0 : c.x0, s1 = fastX ? c.y1 : c.x1;
  const int64_t f0q = (int64_t)f0 << 32, f1q = (int64_t)f1 << 32;
  const int64_t stepQ = nfast > 1 ? (((int64_t)(f1 - f0)) << 32) / (int64_t)(nfast - 1) : 0;
  const int64_t slopeQ = stepQ / (int64_t)P.dwellT;                    // counts per bus tick, Q32
  const int64_t ofs = ((int64_t)(P.Q + 1) * P.Ps) / 2;                 // pixel centre = mean ADC sample time
  const int32_t rampT = (int32_t)P.rampT, linePer = (int32_t)(P.rampT + P.settleT);
  const int32_t Tg = G_FRAME_BYTES * BYTE_TICKS;
  uint32_t slowK = 0xFFFFFFFF; int32_t slowV = 0;
  auto slowPos = [&](uint32_t k) -> uint16_t {
    if (k != slowK) { slowK = k; slowV = nslow > 1 ? s0 + (s1 - s0) * (int32_t)k / (int32_t)(nslow - 1) : s0; }
    return (uint16_t)slowV;
  };
  auto posAt = [&](uint32_t k, int32_t u, uint32_t ks, uint16_t& x, uint16_t& y) {   // fast axis: line k, u ticks after ramp start; slow axis: line ks
    if (u < 0) u = 0;
    if (u > rampT) u = rampT;
    const bool rev = zig && (k & 1);
    const int64_t d = slopeQ * (int64_t)u;
    const int64_t pq = rev ? (f1q + slopeQ * ofs - d) : (f0q - slopeQ * ofs + d);
    int32_t pf = (int32_t)((pq + 0x80000000LL) >> 32);
    pf = pf < 0 ? 0 : pf > 65535 ? 65535 : pf;
    const uint16_t ps = slowPos(ks);
    if (fastX) { x = (uint16_t)pf; y = ps; } else { x = ps; y = (uint16_t)pf; }
  };
  uint32_t tlLine = 0; bool tlEnd = false;
  int32_t tlR = (G_DATA_BYTES + G_FRAME_BYTES / 2) * BYTE_TICKS;           // centre of frame 0's hold interval
  const int32_t endGuard = (int32_t)(P.Ps / 2);                            // keeps the last sample of a line clear of the next line's first frame
  auto tlNorm = [&]() {                      // a frame belongs to the line in which its hold interval STARTS
    while (!tlEnd && tlR - Tg / 2 >= rampT + endGuard) {
      if (tlLine + 1 >= nslow) { tlEnd = true; tlR = rampT; }
      else { tlLine++; tlR -= linePer; }
    }
  };
  tlNorm();
  uint32_t gProd = 0;
  uint16_t lastX = galvoX, lastY = galvoY;
  auto produce = [&](bool started) {
    uint32_t cons = started ? galvoBytesDone() / G_FRAME_BYTES : 0;
    if (started && cons >= gProd) {                                   // DMA caught up: it played stale frames
      late += cons - gProd + 1;
      while (gProd <= cons) { if (!tlEnd) { tlR += Tg; tlNorm(); } gProd++; }
    }
    while (gProd - cons < G_RING_FRAMES - 2) {
      uint16_t x, y;
      // slow axis: with a line settle it steps after the ramp has ended; without one, at the nearest frame
      const uint32_t ks = (P.settleS == 0 && !tlEnd && tlR >= rampT && tlLine + 1 < nslow) ? tlLine + 1 : tlLine;
      posAt(tlLine, tlR, ks, x, y);
      buildFrame(&gRing[(gProd & (G_RING_FRAMES - 1)) * G_FRAME_BYTES], x, y);
      lastX = x; lastY = y;
      gProd++;
      if (!tlEnd) { tlR += Tg; tlNorm(); }
    }
  };

  // ---- ADC sample -> pixel state machine ----
  uint32_t cIdx = 0, cLine = 0, cLeft = P.rampS, cc = 0, mm = 0;
  bool cSettle = false, finished = false;
  uint32_t sum[NUM_ADC_CHANNELS] = {0};
  auto feed = [&](uint16_t v) {
    if (cSettle) { if (--cLeft == 0) { cSettle = false; cLeft = P.rampS; } return; }
    sum[cc] += v;
    if (++cc == nch) {
      cc = 0;
      if (++mm == P.M) {
        mm = 0;
        for (uint32_t i = 0; i < nch; i++) { outQ[outHead++ & (OUTQ_VALUES - 1)] = (uint16_t)(sum[i] / P.M); sum[i] = 0; }
      }
    }
    if (--cLeft == 0) {
      if (++cLine >= nslow) finished = true;
      else if (P.settleS) { cSettle = true; cLeft = P.settleS; }
      else cLeft = P.rampS;
    }
  };
  auto consume = [&]() {
    const uint32_t wr = adcSamplesDone();
    if (wr - cIdx > A_RING_SAMPLES - 16) {                              // overrun: oldest samples were overwritten
      const uint32_t lost = wr - cIdx - (A_RING_SAMPLES - 16);
      late += lost;
      for (uint32_t i = 0; i < lost && !finished; i++) {
        while (outFree() < nch) sendScanPacket(true);                     // keep pixel numbering intact: wait for the host
        feed(0); cIdx++;
      }
    }
    while (cIdx != wr && !finished && outFree() >= nch) { feed(aRing[cIdx & (A_RING_SAMPLES - 1)]); cIdx++; }
  };

  // ---- go ----
  // Beam: the shutter is mechanical and slow, so with auto blank it is opened once, here (the start settle time is
  // the shutter's opening time), stays open for the whole plane, and is blocked again when the scan ends.
  uint16_t px, py;
  posAt(0, 0, 0, px, py);
  xy2Send(px, py);                                                      // park at the start of line 0
  lastX = px; lastY = py;
  if (autoBlank) setBlank(false);
  bool aborted = scanWaitUs(c.startSettleUs);
  uint32_t lastFlushMs = millis(), lastProgressMs = millis(), lastWr = 0;
  const uint32_t stallMs = 200 + 4 * (P.Ps / BUS_MHZ) / 1000;

  if (!aborted) {
    gBytesLast = aSamplesLast = 0; galvoWraps = adcWraps = 0;
    DMA_CERR = DMA_CERR_CAEI; DMA_CINT = DMA_CINT_CAIR; DMA_CDNE = DMA_CDNE_CADN;
    for (int f = 0; f < G_RING_FRAMES; f++) buildFrame(&gRing[f * G_FRAME_BYTES], px, py);   // harmless if never refilled in time
    produce(false);                                                     // pre-fill the galvo ring

    TCD_t* g = TCD_OF(DMA_CH_GALVO); memset(g, 0, sizeof(TCD_t));
    g->SADDR = gRing; g->SOFF = 1; g->ATTR = DMA_TCD_ATTR_SMOD(13);
    g->NBYTES = 1; g->SLAST = 0; g->DADDR = (volatile void*)&GPIOD_PDOR; g->DOFF = 0;
    g->BITER = g->CITER = G_RING_BYTES; g->DLASTSGA = 0; g->CSR = DMA_TCD_CSR_INTMAJOR;
    TCD_t* s = TCD_OF(DMA_CH_ADCSTART); memset(s, 0, sizeof(TCD_t));
    s->SADDR = sc1aTab; s->SOFF = 4; s->ATTR = DMA_TCD_ATTR_SSIZE(2) | DMA_TCD_ATTR_DSIZE(2);
    s->NBYTES = 4; s->SLAST = -4 * (int32_t)nsel; s->DADDR = (volatile void*)&ADC0_SC1A; s->DOFF = 0;
    s->BITER = s->CITER = nsel; s->DLASTSGA = 0; s->CSR = 0;
    TCD_t* r = TCD_OF(DMA_CH_ADCRES); memset(r, 0, sizeof(TCD_t));
    r->SADDR = &ADC0_RA; r->SOFF = 0; r->ATTR = DMA_TCD_ATTR_SSIZE(1) | DMA_TCD_ATTR_DSIZE(1) | DMA_TCD_ATTR_DMOD(12);
    r->NBYTES = 2; r->SLAST = 0; r->DADDR = aRing; r->DOFF = 2;
    r->BITER = r->CITER = A_RING_SAMPLES; r->DLASTSGA = 0; r->CSR = DMA_TCD_CSR_INTMAJOR;

    DMAMUX0_CHCFG1 = 0; DMAMUX0_CHCFG2 = 0; DMAMUX0_CHCFG3 = 0;
    DMAMUX0_CHCFG1 = DMAMUX_ENABLE | DMAMUX_SOURCE_FTM1_CH0;               // galvo bytes: FTM1 channel-0 compare
    DMAMUX0_CHCFG2 = DMAMUX_ENABLE | DMAMUX_SOURCE_FTM2_CH0;               // ADC starts: FTM2 channel-0 compare
    DMAMUX0_CHCFG3 = DMAMUX_ENABLE | DMAMUX_SOURCE_ADC0;                    // ADC conversion complete
    ADC0_SC2 |= ADC_SC2_DMAEN;
    FTM1_SC = 0; FTM1_CNT = 0; FTM1_MOD = BYTE_TICKS - 1;
    FTM1_C0SC = 0x28; (void)FTM1_C0SC; FTM1_C0SC = 0x69;                    // compare event -> DMA request (as OctoWS2811)
    FTM1_C0V = BYTE_TICKS - 2;
    FTM2_SC = 0; FTM2_CNT = 0; FTM2_MOD = P.Ps - 1;
    FTM2_C0SC = 0x28; (void)FTM2_C0SC; FTM2_C0SC = 0x69;
    FTM2_C0V = P.Ps - 2;
    DMA_SERQ = DMA_CH_ADCRES; DMA_SERQ = DMA_CH_ADCSTART; DMA_SERQ = DMA_CH_GALVO;
    noInterrupts();
    FTM1_SC = FTM_SC_CLKS(1) | FTM_SC_PS(0);                            // t = 0 for both streams (bus clock)
    FTM2_SC = FTM_SC_CLKS(1) | FTM_SC_PS(0);
    interrupts();

    while (!finished && !aborted) {
      produce(true);
      consume();
      const uint32_t avail = outHead - outTail;
      if (avail >= (SCAN_PKT_VALUES / nch) * nch) { if (sendScanPacket(false)) lastFlushMs = millis(); }
      else if (avail && millis() - lastFlushMs >= SCAN_FLUSH_MS) { if (sendScanPacket(false)) lastFlushMs = millis(); }
      scanHousekeep();
      if (scanAbortReq) aborted = true;
      if (cIdx != lastWr) { lastWr = cIdx; lastProgressMs = millis(); }
      else if (millis() - lastProgressMs > stallMs) { aborted = true; sendPacket(RSP_TEXT, (const uint8_t*)"scan stalled: no ADC samples", 28); scanDebugDump(); }
    }
    scanHwStop();
  }

  if (autoBlank) setBlank(true);
  while (outHead != outTail) sendScanPacket(true);
  analogReadAveraging(adcAverages);
  galvoX = lastX; galvoY = lastY;
  scanActive = false;

  uint8_t d[15], *q = d;
  q = wrU16(q, scanFrameId);
  *q++ = aborted ? 1 : 0;
  q = wrU32(q, scanPktStart);
  q = wrU32(q, micros() - beginUs);
  q = wrU32(q, late);
  sendPacket(RSP_SCAN_DONE, d, q - d);
}


// ---------------------------------------------------------------------------
//  DEMO MODES (CMD_DEMO): bounding box and Pong. Both are driven from loop() with plain xy2Send()
//  calls, hold the beam open while they run and block it again when they stop. They own the galvo
//  and beam (scan / galvo / blank commands are refused meanwhile) and touch nothing else.
// ---------------------------------------------------------------------------
#define BBOX_STEP_COUNTS   50      // galvo counts per step along the box
#define BBOX_STEP_US       500     // time per step (= 0.1 count/us)
#define PONG_POINT_US      150     // time per drawn point (vector display; shutter stays open)
#define PONG_PAD_POINT_US  300     // paddles are drawn at half speed so they come out brighter
#define PONG_PAD_SHIFT     50.0f    // counts between the down stroke and the up stroke of a paddle
#define PONG_BALL_PTS      20
#define PONG_PAD_PTS       10
#define PONG_BALL_DIA      0.05f   // of the field height
#define PONG_PAD_LEN       0.20f   // of the field height
#define PONG_SERVE_MS      1200
#define PONG_MISS_PROB     11      // percent of returns the computer deliberately misses

static uint16_t dmX0, dmY0, dmX1, dmY1;            // corners as given by the host
static uint32_t demoNextUs;

// -- bounding box --
static int32_t bbX, bbY;
static uint8_t bbEdge;
static void bboxCorner(uint8_t i, int32_t& x, int32_t& y) {
  switch (i & 3) {
    case 0: x = dmX0; y = dmY0; break;
    case 1: x = dmX1; y = dmY0; break;
    case 2: x = dmX1; y = dmY1; break;
    default: x = dmX0; y = dmY1; break;
  }
}
static inline int32_t stepToward(int32_t from, int32_t to, int32_t step) {
  const int32_t d = to - from;
  return d > step ? from + step : d < -step ? from - step : to;
}
static void bboxStep() {
  int32_t tx, ty;
  bboxCorner(bbEdge + 1, tx, ty);
  bbX = stepToward(bbX, tx, BBOX_STEP_COUNTS);
  bbY = stepToward(bbY, ty, BBOX_STEP_COUNTS);
  if (bbX == tx && bbY == ty) bbEdge = (bbEdge + 1) & 3;     // reached a corner: head for the next one
  xy2Send(bbX, bbY);
}

// -- pong (field units are galvo counts, origin at the top-left corner) --
static float pgW, pgH, pgR, pgPH;                    // field size, ball radius, paddle half length
static float pgBx, pgBy, pgVx, pgVy, pgPad[2], pgAim[2];
static int8_t pgMissDir[2];
static bool pgMiss[2];
static uint16_t pgScore[2];
static bool pgPaused;
static uint32_t pgResumeMs, pgLastUs;
static float pgCos[PONG_BALL_PTS + 1], pgSin[PONG_BALL_PTS + 1];
static uint16_t pgPx[4 * PONG_BALL_PTS + 24], pgPy[4 * PONG_BALL_PTS + 24];
static uint16_t pgDw[4 * PONG_BALL_PTS + 24];            // time to hold each point, us
static uint8_t pgN, pgI;
static uint32_t pgPeriod = PONG_POINT_US;

static inline float frand() { return random(10001) * 0.0001f; }          // 0..1

static void pongRollAim(uint8_t side) {                 // decide how well this side will return the next shot
  pgMiss[side] = (random(100) < PONG_MISS_PROB);
  pgMissDir[side] = 0;
  pgAim[side] = pgMiss[side] ? (pgPH + pgR + 0.04f * pgH) * (1.0f + 0.6f * frand())
                             : (frand() * 1.2f - 0.6f) * pgPH;
}
static float pongPredict(uint8_t side) {                // ball y when it reaches that side's paddle line
  const float dist = side == 0 ? pgBx - pgR : pgW - pgR - pgBx;
  const float t = dist > 0 ? dist / fabsf(pgVx) : 0;
  const float lo = pgR, span = pgH - 2 * pgR;
  float m = fmodf(pgBy - lo + pgVy * t, 2 * span);
  if (m < 0) m += 2 * span;
  if (m > span) m = 2 * span - m;
  return lo + m;
}
static void pongServe() {
  pgBx = pgW / 2; pgBy = pgH / 2;
  const bool right = random(2);
  pgVx = (right ? 1 : -1) * 0.55f * pgW;
  pgVy = (random(2) ? 1 : -1) * (0.1f + 0.3f * frand()) * pgH;
  pgPaused = false;
  pongRollAim(right ? 1 : 0);
}
static void pongSendScore() {
  char t[24];
  uint8_t n = 0;
  const char* s = "Pong ";
  while (*s) t[n++] = *s++;
  for (int k = 0; k < 2; k++) {
    char d[6]; int m = 0; uint16_t v = pgScore[k];
    do { d[m++] = '0' + v % 10; v /= 10; } while (v);
    while (m) t[n++] = d[--m];
    if (k == 0) t[n++] = '-';
  }
  sendPacket(RSP_TEXT, (const uint8_t*)t, n);
}
static void pongScore(uint8_t side) {                   // ball went past the opposite edge
  pgScore[side]++;
  pongSendScore();
  pgBx = pgW / 2; pgBy = pgH / 2; pgVx = pgVy = 0;
  pgPaused = true; pgResumeMs = millis() + PONG_SERVE_MS;
}
static void pongPhysics(float dt) {
  if (demoMode == DEMO_BALL) {                          // lone ball: bounces off all four edges
    pgBx += pgVx * dt; pgBy += pgVy * dt;
    if (pgBx < pgR) { pgBx = pgR; pgVx = fabsf(pgVx); }
    if (pgBx > pgW - pgR) { pgBx = pgW - pgR; pgVx = -fabsf(pgVx); }
    if (pgBy < pgR) { pgBy = pgR; pgVy = fabsf(pgVy); }
    if (pgBy > pgH - pgR) { pgBy = pgH - pgR; pgVy = -fabsf(pgVy); }
    return;
  }
  const float padSpeed = 0.9f * pgH;
  for (uint8_t s = 0; s < 2; s++) {                     // computer paddles
    float target = pgH / 2;
    const bool approaching = !pgPaused && (s == 0 ? pgVx < 0 : pgVx > 0);
    if (approaching) {
      const float pred = pongPredict(s);
      if (pgMiss[s]) {
        if (!pgMissDir[s]) pgMissDir[s] = pred < pgH / 2 ? 1 : -1;      // miss toward the side with more room
        target = pred + pgMissDir[s] * pgAim[s];
      } else target = pred + pgAim[s];
    }
    if (target < pgPH) target = pgPH;
    if (target > pgH - pgPH) target = pgH - pgPH;
    const float d = target - pgPad[s], m = padSpeed * dt;
    pgPad[s] += d > m ? m : d < -m ? -m : d;
  }
  if (pgPaused) { if ((int32_t)(millis() - pgResumeMs) >= 0) pongServe(); return; }

  pgBx += pgVx * dt; pgBy += pgVy * dt;
  if (pgBy < pgR) { pgBy = pgR; pgVy = fabsf(pgVy); }
  if (pgBy > pgH - pgR) { pgBy = pgH - pgR; pgVy = -fabsf(pgVy); }
  for (uint8_t s = 0; s < 2; s++) {
    const bool towards = s == 0 ? pgVx < 0 : pgVx > 0;
    const float edge = s == 0 ? pgBx - pgR : pgW - pgR - pgBx;                 // gap between ball and paddle line
    if (towards && edge <= 0 && fabsf(pgBy - pgPad[s]) <= pgPH + pgR) {        // paddle hit
      pgBx = s == 0 ? pgR : pgW - pgR;
      const float cap = 1.1f * pgW;
      float vx = fabsf(pgVx) * 1.04f; if (vx > cap) vx = cap;
      pgVx = s == 0 ? vx : -vx;
      pgVy += 0.5f * pgH * (pgBy - pgPad[s]) / (pgPH + pgR);                   // spin from where it struck
      if (pgVy > 0.9f * pgH) pgVy = 0.9f * pgH;
      if (pgVy < -0.9f * pgH) pgVy = -0.9f * pgH;
      pongRollAim(1 - s);
    }
  }
  if (pgBx <= 0) pongScore(1);
  else if (pgBx >= pgW) pongScore(0);
}
static inline void pongAdd(float x, float y, uint16_t dwellUs = PONG_POINT_US) {
  if (pgN >= sizeof(pgPx) / sizeof(pgPx[0])) return;
  const float fx = dmX0 + x + 0.5f, fy = dmY0 + y + 0.5f;
  pgPx[pgN] = fx < 0 ? 0 : fx > 65535 ? 65535 : (uint16_t)fx;
  pgPy[pgN] = fy < 0 ? 0 : fy > 65535 ? 65535 : (uint16_t)fy;
  pgDw[pgN] = dwellUs;
  pgN++;
}
static void pongPaddle(float x, float yc, float shift) {   // down at x, then up again shifted by `shift` counts (inward)
  for (int i = 0; i < PONG_PAD_PTS; i++) {
    const float y = yc - pgPH + 2.0f * pgPH * i / (PONG_PAD_PTS - 1);
    pongAdd(x, y, PONG_PAD_POINT_US); if (i == 0) pongAdd(x, y, PONG_PAD_POINT_US);
  }
  for (int i = PONG_PAD_PTS - 1; i >= 0; i--)
    pongAdd(x + shift, yc - pgPH + 2.0f * pgPH * i / (PONG_PAD_PTS - 1), PONG_PAD_POINT_US);
}
static void pongBuildFrame() {                          // left paddle, ball, right paddle (vector refresh)
  pgN = 0;
  if (demoMode == DEMO_PONG) pongPaddle(0, pgPad[0], PONG_PAD_SHIFT);
  if (!pgPaused || ((millis() / 150) & 1)) {            // the waiting ball blinks
    for (int i = 0; i <= 2 * PONG_BALL_PTS; i++) {      // two laps of the circle
      const int k = i % PONG_BALL_PTS;
      pongAdd(pgBx + pgR * pgCos[k], pgBy + pgR * pgSin[k]); if (i == 0) pongAdd(pgBx + pgR, pgBy);
    }
  }
  if (demoMode == DEMO_PONG) pongPaddle(pgW, pgPad[1], -PONG_PAD_SHIFT);
  pgI = 0;
}
static void pongStep() {
  if (pgI >= pgN) {
    const uint32_t now = micros();
    float dt = (now - pgLastUs) * 1e-6f;
    if (dt > 0.05f) dt = 0.05f;
    pgLastUs = now;
    pongPhysics(dt);
    pongBuildFrame();
  }
  xy2Send(pgPx[pgI], pgPy[pgI]);
  pgPeriod = pgDw[pgI];
  pgI++;
}

static void demoStop() {
  if (demoMode == DEMO_OFF) return;
  demoMode = DEMO_OFF;
  setBlank(true);
}
static bool demoStart(uint8_t mode, uint16_t xa, uint16_t ya, uint16_t xb, uint16_t yb) {
  if (mode == DEMO_PONG || mode == DEMO_BALL) {         // normalise to top-left / bottom-right
    dmX0 = min(xa, xb); dmX1 = max(xa, xb); dmY0 = min(ya, yb); dmY1 = max(ya, yb);
    pgW = dmX1 - dmX0; pgH = dmY1 - dmY0;
    if (pgW < 200 || pgH < 200) return false;
    pgR = 0.5f * PONG_BALL_DIA * pgH; pgPH = 0.5f * PONG_PAD_LEN * pgH;
    for (int i = 0; i <= PONG_BALL_PTS; i++) {
      pgCos[i] = cosf(6.2831853f * i / PONG_BALL_PTS); pgSin[i] = sinf(6.2831853f * i / PONG_BALL_PTS);
    }
    pgPad[0] = pgPad[1] = pgH / 2; pgScore[0] = pgScore[1] = 0;
    randomSeed(micros());
    pgBx = pgW / 2; pgBy = pgH / 2; pgVx = pgVy = 0;
    pgPaused = true; pgResumeMs = millis() + PONG_SERVE_MS;
    pgN = pgI = 0; pgLastUs = micros();
    if (mode == DEMO_BALL) pongServe();                 // no pause, no paddles
  } else {
    dmX0 = xa; dmY0 = ya; dmX1 = xb; dmY1 = yb;
    int32_t x, y; bboxCorner(0, x, y);
    bbX = x; bbY = y; bbEdge = 0;
    xy2Send(bbX, bbY);
  }
  demoMode = mode;
  demoNextUs = micros();
  setBlank(false);
  return true;
}
static void demoPoll() {
  if (demoMode == DEMO_OFF) return;
  const uint32_t now = micros();
  if ((int32_t)(now - demoNextUs) < 0) return;
  if (demoMode == DEMO_BBOX) bboxStep(); else pongStep();
  const uint32_t period = demoMode == DEMO_BBOX ? BBOX_STEP_US : pgPeriod;   // hold time of the point just sent
  demoNextUs += period;
  if ((int32_t)(now - demoNextUs) > 2000) demoNextUs = now + period;      // fell behind: do not burst
}

static void handleScanSetup(uint8_t type, const uint8_t* p, uint16_t len) {
  if (len != 28) { sendError(type, ERR_LENGTH); return; }
  ScanCfg c;
  ScanPlan plan;
  c.pattern = p[0]; c.chmask = p[1]; c.flags = p[2];
  c.x0 = rdU16(p + 4);  c.y0 = rdU16(p + 6);  c.x1 = rdU16(p + 8);  c.y1 = rdU16(p + 10);
  c.nx = rdU16(p + 12); c.ny = rdU16(p + 14);
  c.dwellUs = rdU32(p + 16); c.lineSettleUs = rdU32(p + 20); c.startSettleUs = rdU32(p + 24);
  c.nch = __builtin_popcount(c.chmask);
  const uint8_t allCh = (1u << NUM_ADC_CHANNELS) - 1;
  if (c.pattern > 3 || c.nch == 0 || (c.chmask & ~allCh) || c.nx < 1 || c.ny < 1 ||
      c.nx > SCAN_MAX_DIM || c.ny > SCAN_MAX_DIM || c.dwellUs < scanMinDwellUs(c.nch) ||
      c.lineSettleUs > 10000000UL || c.startSettleUs > 10000000UL || !scanMakePlan(c, plan)) {
    sendError(type, ERR_PARAM); scanValid = false; return;
  }
  scanCfg = c; scanValid = true;
  uint8_t a[13], *q = a;
  q = wrU32(q, (uint32_t)c.nx * c.ny);
  q = wrU32(q, scanEstimateUs(c, plan));
  q = wrU32(q, scanMinDwellUs(c.nch));
  *q++ = c.nch;
  sendPacket(RSP_SCAN_ACK, a, q - a);
}

static void zMoveTo(uint8_t type, int64_t target) {
  if (!zEnabled) { sendError(type, ERR_Z_DISABLED); return; }
  zTarget = zClamp(target);
}

static void handlePacket(uint8_t type, const uint8_t* p, uint16_t len) {
  if (scanActive && type != CMD_PING && type != CMD_SCAN_ABORT && type != CMD_Z_STOP && type != CMD_GET_INFO) {
    sendError(type, ERR_BUSY);           // the scan owns the galvo, ADC and beam until it ends
    return;
  }
  if (demoMode && (type == CMD_SCAN_SETUP || type == CMD_SCAN_START || type == CMD_GALVO_SET || type == CMD_BLANK)) {
    sendError(type, ERR_BUSY);           // a demo owns the galvo and beam until the host stops it
    return;
  }
  switch (type) {
    case CMD_DEMO: {
      NEED_LEN(9);                       // u8 mode (0 off, 1 bounding box, 2 pong, 3 ball only), u16 x0, y0, x1, y1 (top-left, bottom-right)
      if (p[0] == DEMO_OFF) { demoStop(); sendStatus(); break; }
      if (p[0] > DEMO_BALL || !demoStart(p[0], rdU16(p + 1), rdU16(p + 3), rdU16(p + 5), rdU16(p + 7))) { sendError(type, ERR_PARAM); return; }
      sendStatus();
      break;
    }
    case CMD_SCAN_SETUP:
      handleScanSetup(type, p, len);
      break;
    case CMD_SCAN_START:
      NEED_LEN(2);
      if (!scanValid) { sendError(type, ERR_NOT_READY); return; }
      scanFrameId = rdU16(p);
      scanStartReq = true;               // runs from loop(), outside the packet parser
      break;
    case CMD_SCAN_ABORT:
      scanAbortReq = true;
      break;
    case CMD_PING:
      sendPacket(RSP_PONG, p, len);
      break;
    case CMD_GET_INFO:
      sendInfo(); sendZConfig(); sendStatus();
      break;
    case CMD_BLANK:
      NEED_LEN(1);
      setBlank(p[0] != 0);
      sendStatus();
      break;
    case CMD_GALVO_SET:
      NEED_LEN(4);
      xy2Send(rdU16(p), rdU16(p + 2));
      break;
    case CMD_ADC_READ:
      NEED_LEN(0);
      sendAdcSample();
      break;
    case CMD_ADC_STREAM: {
      NEED_LEN(2);
      uint16_t hz = rdU16(p);
      if (hz > ADC_MAX_STREAM_HZ) { sendError(type, ERR_PARAM); return; }
      adcStreamPeriodUs = hz ? 1000000UL / hz : 0;
      adcStreamLast = micros();
      sendStatus();
      break;
    }
    case CMD_ADC_CONFIG: {
      NEED_LEN(1);
      uint8_t a = p[0];
      if (a != 1 && a != 4 && a != 8 && a != 16 && a != 32) { sendError(type, ERR_PARAM); return; }
      adcAverages = a; analogReadAveraging(a);
      sendInfo();
      break;
    }
    case CMD_Z_MOVE_REL:  NEED_LEN(4); zMoveTo(type, (int64_t)zTarget + rdI32(p)); break;
    case CMD_Z_MOVE_ABS:  NEED_LEN(4); zMoveTo(type, rdI32(p)); break;
    case CMD_Z_STOP:      NEED_LEN(0); zStopReq = true; break;
    case CMD_Z_JOG: {
      NEED_LEN(1);
      int8_t d = (int8_t)p[0];
      if (d == 0) zStopReq = true; else zMoveTo(type, d > 0 ? zLimMax : zLimMin);
      break;
    }
    case CMD_Z_SET_POS:
      NEED_LEN(4);
      if (zMoving) { sendError(type, ERR_Z_BUSY); return; }
      noInterrupts(); zPos = zTarget = rdI32(p); interrupts();
      sendStatus();
      break;
    case CMD_Z_CONFIG: {
      NEED_LEN(16);
      uint32_t sps = rdU32(p), acc = rdU32(p + 4);
      int32_t lo = rdI32(p + 8), hi = rdI32(p + 12);
      if (lo > hi) { sendError(type, ERR_PARAM); return; }
      zApplyConfig(sps, acc); zLimMin = lo; zLimMax = hi;
      sendZConfig();
      break;
    }
    case CMD_Z_ENABLE:
      NEED_LEN(1);
      if (!p[0]) zStopReq = true;
      zEnable(p[0] != 0);
      sendStatus();
      break;
    default:
      sendError(type, ERR_UNKNOWN);
  }
}

// ---------------------------------------------------------------------------
//  Receive state machine (resynchronises on bad CRC / timeouts)
// ---------------------------------------------------------------------------
static void pollSerial() {
  enum { S_SOF0, S_SOF1, S_TYPE, S_LEN0, S_LEN1, S_PAYLOAD, S_CRC0, S_CRC1 };
  static uint8_t st = S_SOF0, type, payload[RX_MAX_PAYLOAD];
  static uint16_t len, idx, crc, rxCrc;
  static uint32_t lastByteMs;

  if (st != S_SOF0 && millis() - lastByteMs > 100) st = S_SOF0;   // stalled partial packet

  int n = Serial.available();
  while (n-- > 0) {
    uint8_t b = Serial.read();
    lastByteMs = millis();
    switch (st) {
      case S_SOF0: if (b == SOF0) st = S_SOF1; break;
      case S_SOF1: st = (b == SOF1) ? S_TYPE : (b == SOF0 ? S_SOF1 : S_SOF0); break;
      case S_TYPE: type = b; crc = crc16(0xFFFF, &b, 1); st = S_LEN0; break;
      case S_LEN0: len = b; crc = crc16(crc, &b, 1); st = S_LEN1; break;
      case S_LEN1:
        len |= (uint16_t)b << 8; crc = crc16(crc, &b, 1); idx = 0;
        st = (len > RX_MAX_PAYLOAD) ? S_SOF0 : (len ? S_PAYLOAD : S_CRC0);
        break;
      case S_PAYLOAD:
        payload[idx++] = b; crc = crc16(crc, &b, 1);
        if (idx == len) st = S_CRC0;
        break;
      case S_CRC0: rxCrc = b; st = S_CRC1; break;
      case S_CRC1:
        rxCrc |= (uint16_t)b << 8;
        st = S_SOF0;
        if (rxCrc == crc) handlePacket(type, payload, len);
        break;
    }
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LASER_BLANK_PIN, OUTPUT);
  setBlank(true);                 // beam blocked until the host says otherwise
  xy2Begin();
  zBegin();                       // takes PIT0 (IntervalTimer); the scan uses FTM1, FTM2 and DMA channels 1-3
  scanHwInit();
  adcBegin();
  Serial.begin(115200);           // baud rate is ignored by Teensy USB serial
}

void loop() {
  static bool wasConnected = false;
  static uint32_t lastStatus = 0;

  pollSerial();

  bool connected = Serial;        // true while the host has the port open (DTR asserted)
  digitalWrite(LED_BUILTIN, connected);
  if (wasConnected && !connected) {   // host went away: make everything safe
    adcStreamPeriodUs = 0;
    zStopReq = true;
    demoMode = DEMO_OFF;
    setBlank(true);
  }
  wasConnected = connected;
  if (!connected) { scanStartReq = false; return; }

  demoPoll();

  if (scanStartReq) {
    scanStartReq = false;
    runScan();
    adcStreamLast = micros();
    return;
  }

  uint32_t nowUs = micros();
  if (adcStreamPeriodUs && (uint32_t)(nowUs - adcStreamLast) >= adcStreamPeriodUs) {
    adcStreamLast += adcStreamPeriodUs;
    if ((uint32_t)(nowUs - adcStreamLast) > 2 * adcStreamPeriodUs) adcStreamLast = nowUs;  // fell behind
    sendAdcSample();
  }

  uint32_t nowMs = millis();
  if (nowMs - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = nowMs;
    sendStatus();
  }
}
