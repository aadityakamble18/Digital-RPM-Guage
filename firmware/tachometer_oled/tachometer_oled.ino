/*
  Maruti 800 Tachometer  (3-cyl, 4-stroke, 1.5 ignition pulses / rev)
  Target : AVR Uno / Nano / Pro Mini + SSD1306 128x32 I2C OLED
  Needs  : Arduino AVR core >= 1.8.3 (Wire timeout API), Adafruit_SSD1306 2.x

  Design goals
  ------------
  1. Never miss or mistime an ignition pulse  -> interrupt is NEVER detached.
  2. Never block the main loop for a whole frame -> the frame buffer is pushed
     to the OLED in small 16-byte chunks, only inside the quiet gap that
     follows each spark (EMI is worst at the spark itself).
  3. Self-healing display -> every frame re-sends addressing + "display on" +
     charge-pump commands, full re-init every few seconds, bus-clear (9 clocks +
     STOP) and re-init after repeated I2C faults, I2C hardware timeout, and an
     optional hardware watchdog as last resort.
  4. Cheap math -> integer-only RPM, timestamp ring buffer, fillRect for the bar,
     redraw only when the shown value changes (plus a slow heartbeat).
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <util/atomic.h>

#ifndef __AVR__
#error "This sketch targets AVR boards (Uno / Nano / Pro Mini)."
#endif

// =========================================================
// USER CONFIGURATION
// =========================================================
// Set to 0 if your Nano has the OLD bootloader (see notes at the end of file).
#define USE_WATCHDOG        1
#define WATCHDOG_TIMEOUT    WDTO_500MS

// ---- OLED ----
#define SCREEN_WIDTH        128
#define SCREEN_HEIGHT       32
#define OLED_ADDR           0x3C
#define OLED_RESET          -1
#define I2C_HZ              400000UL

// ---- Bar graph geometry (unchanged layout) ----
#define BAR_X               12
#define BAR_Y               20
#define BAR_WIDTH           104
#define BAR_HEIGHT          8
constexpr int16_t  BAR_INNER_W       = BAR_WIDTH - 2;   // 102 px
constexpr uint16_t BAR_FULL_SCALE    = 8000;            // RPM at full bar
constexpr int16_t  REDLINE_COL       = 82;              // stripes start here (~80 %)

// ---- Pulse / RPM ----
constexpr uint8_t  PULSE_PIN             = 2;           // INT0
constexpr uint16_t PULSES_PER_REV_X10    = 15;          // 1.5 pulses per rev
constexpr unsigned long MIN_PULSE_US     = 4000UL;      // noise filter (> 10 000 RPM rejected)
constexpr unsigned long ENGINE_TIMEOUT_US= 500000UL;    // no pulse for 0.5 s -> 0 RPM
constexpr uint16_t RPM_MAX               = 9999;
constexpr uint16_t RPM_STEP              = 10;          // displayed RPM resolution
// RPM = intervals * RPM_NUMERATOR / span_us   (60e6 * 10 / 15 = 40 000 000)
constexpr unsigned long RPM_NUMERATOR    = 600000000UL / PULSES_PER_REV_X10;

constexpr uint8_t  TS_N    = 4;                         // 4 timestamps = 3 intervals
constexpr uint8_t  TS_MASK = TS_N - 1;
static_assert((TS_N & TS_MASK) == 0, "TS_N must be a power of two");

// ---- Display timing ----
constexpr unsigned long FRAME_MIN_MS    = 40;           // max ~25 FPS
constexpr unsigned long HEARTBEAT_MS    = 250;          // redraw even if RPM unchanged
constexpr unsigned long FULL_REINIT_MS  = 3000;         // full OLED re-init period
constexpr unsigned long STARVE_MS       = 150;          // send anyway if window never opens

// ---- EMI-aware I2C scheduling ----
constexpr uint16_t BUF_BYTES   = (SCREEN_WIDTH * SCREEN_HEIGHT) / 8;   // 512
constexpr uint8_t  CHUNK_BYTES = 16;                                   // fits Wire's 32-byte buffer
static_assert((BUF_BYTES % CHUNK_BYTES) == 0, "chunk must divide buffer");
// time for one chunk: (addr + control + data) bytes * 9 clocks + overhead
constexpr unsigned long CHUNK_US     = ((unsigned long)(CHUNK_BYTES + 3) * 9UL * 1000000UL) / I2C_HZ;
constexpr unsigned long EMI_QUIET_US = 400;   // wait this long after a spark before touching the bus
constexpr unsigned long GUARD_US     = 250;   // keep this margin before the predicted next spark

// =========================================================
// EARLY WATCHDOG DISABLE (runs before main, saves reset cause)
// =========================================================
uint8_t g_mcusr __attribute__((section(".noinit")));
void earlyWdtDisable(void) __attribute__((naked, used, section(".init3")));
void earlyWdtDisable(void) {
  g_mcusr = MCUSR;
  MCUSR = 0;
  wdt_disable();
}

// =========================================================
// GLOBALS
// =========================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET, I2C_HZ, I2C_HZ);

// ISR-shared state
volatile unsigned long g_ts[TS_N] = {0};
volatile uint8_t g_head  = 0;     // next write slot
volatile uint8_t g_count = 0;     // valid timestamps (0..TS_N)
volatile uint8_t g_seq   = 0;     // increments on every accepted pulse

// Main-loop state
uint16_t g_rpm      = 0;          // measured
uint16_t g_dispRpm  = 0;          // rounded for display
uint16_t g_drawnRpm = 0xFFFF;     // last value rendered (0xFFFF forces redraw)

bool     g_displayOk   = false;
bool     g_txActive    = false;
int16_t  g_txPos       = -1;      // -1 = header, else byte offset in frame buffer
uint8_t  g_failStreak  = 0;
unsigned long g_lastFrameMs = 0;
unsigned long g_lastChunkMs = 0;
unsigned long g_lastInitMs  = 0;

struct Snap {
  unsigned long ts[TS_N];
  unsigned long now;
  uint8_t head, count, seq;
};

// Explicit function declarations
static void takeSnapshot(Snap &s);
static void updateRpm(const Snap &s);
static bool windowOpen(const Snap &s);
static void serviceDisplay(const Snap &s);

// =========================================================
// INTERRUPT: timestamp every valid falling edge (as short as possible)
// =========================================================
void onPulse() {
  const unsigned long now = micros();
  const uint8_t h = g_head;
  const uint8_t n = g_count;

  // Reject spark-ringing / EMI spikes that follow the previous valid pulse
  if (n && (now - g_ts[(h - 1) & TS_MASK]) < MIN_PULSE_US) return;

  g_ts[h] = now;
  g_head  = (h + 1) & TS_MASK;
  if (n < TS_N) g_count = n + 1;
  g_seq++;
}

static void takeSnapshot(Snap &s) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    s.now   = micros();             // read INSIDE the atomic block -> never older than a timestamp
    s.head  = g_head;
    s.count = g_count;
    s.seq   = g_seq;
    for (uint8_t i = 0; i < TS_N; i++) s.ts[i] = g_ts[i];
  }
}

// =========================================================
// RPM (integer math only)
// =========================================================
static void updateRpm(const Snap &s) {
  static uint8_t lastSeq = 0;

  if (s.count == 0) { g_rpm = 0; return; }

  const unsigned long newest = s.ts[(s.head - 1) & TS_MASK];

  // Engine stopped / stalled
  if ((s.now - newest) > ENGINE_TIMEOUT_US) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      if (g_seq == s.seq) g_count = 0;     // don't wipe a pulse that just arrived
    }
    g_rpm = 0;
    return;
  }

  if (s.seq == lastSeq) return;            // nothing new
  lastSeq = s.seq;
  if (s.count < 2) return;

  const uint8_t iv = s.count - 1;          // 1..3 intervals available
  const unsigned long oldest = s.ts[(s.head - 1 - iv) & TS_MASK];
  const unsigned long span   = newest - oldest;
  if (span == 0) return;

  unsigned long rpm = (iv * RPM_NUMERATOR) / span;
  if (rpm > RPM_MAX) rpm = RPM_MAX;
  g_rpm = (uint16_t)rpm;
}

// =========================================================
// I2C helpers
// =========================================================
static void i2cBegin() {
  Wire.begin();
  Wire.setClock(I2C_HZ);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(2000, true);          // abort + reset TWI if a transfer hangs > 2 ms
#endif
}

static bool wireTimedOut() {
#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) { Wire.clearWireTimeoutFlag(); return true; }
#endif
  return false;
}

// Frees a bus where a slave is holding SDA low (classic EMI lock-up)
static void i2cBusRecover() {
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);

  for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    digitalWrite(SCL, LOW);  pinMode(SCL, OUTPUT);
    delayMicroseconds(5);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(5);
  }
  // Generate a STOP condition
  digitalWrite(SDA, LOW);  pinMode(SDA, OUTPUT);
  delayMicroseconds(5);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(5);
  pinMode(SDA, INPUT_PULLUP);
  delayMicroseconds(5);

  i2cBegin();
}

// Probes the device first (Adafruit's begin() does not check for an ACK)
static bool initDisplay() {
  i2cBegin();
  Wire.beginTransmission(OLED_ADDR);
  const uint8_t err = Wire.endTransmission();
  wireTimedOut();
  if (err != 0) return false;

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) return false;
  Wire.setClock(I2C_HZ);                    // begin() may leave the clock at its "after" value
  return true;
}

// Re-sent at the start of EVERY frame: cheap, and cures most EMI-induced states
static const uint8_t OLED_HEADER[] PROGMEM = {
  0x00,                          // control byte: command stream
  0x20, 0x00,                    // horizontal addressing mode
  0x8D, 0x14,                    // charge pump ON
  0xA4,                          // resume from RAM
  0xA6,                          // normal (non-inverted)
  0xAF,                          // display ON
  0x22, 0x00, (SCREEN_HEIGHT / 8) - 1,   // page range
  0x21, 0x00, SCREEN_WIDTH - 1           // column range (also resets the write pointer)
};

static bool sendHeader() {
  Wire.beginTransmission(OLED_ADDR);
  for (uint8_t i = 0; i < sizeof(OLED_HEADER); i++) Wire.write(pgm_read_byte(&OLED_HEADER[i]));
  return Wire.endTransmission() == 0;
}

static bool sendChunk(uint16_t pos) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write((uint8_t)0x40);                               // data stream
  Wire.write(display.getBuffer() + pos, CHUNK_BYTES);
  return Wire.endTransmission() == 0;
}

// =========================================================
// RENDERING (only touches RAM, no I2C)
// =========================================================
static void renderFrame(uint16_t rpm) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("RPM:"));

  display.setTextSize(2);
  display.setCursor(32, 0);
  display.print(rpm);

  display.setTextSize(1);
  display.setCursor(0, 24);   display.print('0');
  display.setCursor(118, 24); display.print('8');

  display.drawRect(BAR_X, BAR_Y, BAR_WIDTH, BAR_HEIGHT, SSD1306_WHITE);

  for (uint8_t i = 0; i <= 4; i++) {
    const int16_t x = BAR_X + (BAR_WIDTH / 4) * i;
    display.drawFastVLine(x, BAR_Y - 2, 2, SSD1306_WHITE);
    if (i < 4) {
      display.setCursor(x + 1, 12);
      display.print(i * 2);
    }
  }

  int16_t fill = (int16_t)(((unsigned long)rpm * BAR_INNER_W) / BAR_FULL_SCALE);
  if (fill > BAR_INNER_W) fill = BAR_INNER_W;

  const int16_t solid = (fill < REDLINE_COL) ? fill : REDLINE_COL;
  if (solid > 0)
    display.fillRect(BAR_X + 1, BAR_Y + 1, solid, BAR_HEIGHT - 2, SSD1306_WHITE);   // 1 call instead of ~80

  for (int16_t x = REDLINE_COL; x < fill; x += 2)                                   // redline stripes
    display.drawFastVLine(BAR_X + 1 + x, BAR_Y + 1, BAR_HEIGHT - 2, SSD1306_WHITE);
}

// =========================================================
// EMI-QUIET WINDOW: is it safe to put one chunk on the bus right now?
// =========================================================
static bool windowOpen(const Snap &s) {
  if (s.count == 0) return true;                          // engine stopped: no sparks, no EMI

  const unsigned long newest = s.ts[(s.head - 1) & TS_MASK];
  const unsigned long since  = s.now - newest;            // time since last spark
  if (since < EMI_QUIET_US) return false;                 // spark burst still ringing
  if (s.count < 2) return true;                           // cranking: interval unknown

  const unsigned long iv = newest - s.ts[(s.head - 2) & TS_MASK];   // last interval
  return (since + CHUNK_US + GUARD_US) <= iv;             // chunk finishes before next spark
}

static void onI2cFault() {
  g_txActive  = false;
  g_drawnRpm  = 0xFFFF;                                   // force a fresh frame
  if (++g_failStreak >= 2) {                              // persistent fault -> hard recovery
    i2cBusRecover();
    g_displayOk  = initDisplay();
    g_lastInitMs = millis();
    g_failStreak = 0;
  }
}

// =========================================================
// DISPLAY STATE MACHINE (called every loop, never blocks long)
// =========================================================
static void serviceDisplay(const Snap &s) {
  const unsigned long ms = millis();

  if (!g_txActive) {
    const unsigned long age = ms - g_lastFrameMs;
    const bool due = (age >= FRAME_MIN_MS) && (g_dispRpm != g_drawnRpm || age >= HEARTBEAT_MS);
    if (!due) return;

    if (!g_displayOk || (ms - g_lastInitMs) >= FULL_REINIT_MS) {
      g_lastInitMs  = ms;
      g_displayOk   = initDisplay();
      g_lastFrameMs = ms;
      if (!g_displayOk) return;                           // retry at next heartbeat
      return;                                             // fresh snapshot before drawing
    }

    renderFrame(g_dispRpm);
    g_drawnRpm    = g_dispRpm;
    g_lastFrameMs = ms;
    g_lastChunkMs = ms;
    g_txPos       = -1;
    g_txActive    = true;
    return;                                               // snapshot is stale after rendering
  }

  // Push the next piece only inside a quiet gap (or if we have been starved too long)
  if (!windowOpen(s) && (ms - g_lastChunkMs) <= STARVE_MS) return;

  const bool ok = (g_txPos < 0) ? sendHeader() : sendChunk((uint16_t)g_txPos);
  const bool to = wireTimedOut();

  if (ok && !to) {
    g_failStreak  = 0;
    g_lastChunkMs = ms;
    if (g_txPos < 0) {
      g_txPos = 0;
    } else {
      g_txPos += CHUNK_BYTES;
      if (g_txPos >= (int16_t)BUF_BYTES) g_txActive = false;   // frame complete
    }
  } else {
    onI2cFault();
  }
}

// =========================================================
// SETUP
// =========================================================
void setup() {
  pinMode(PULSE_PIN, INPUT_PULLUP);

  i2cBusRecover();                                        // clears a bus left stuck by a previous crash

  g_displayOk = initDisplay();
  for (uint8_t i = 0; i < 10 && !g_displayOk; i++) {      // OLED may power up slower than the MCU
    delay(50);
    g_displayOk = initDisplay();
  }

  const bool wdtReboot = (g_mcusr & _BV(WDRF)) != 0;
  if (g_displayOk && !wdtReboot) {                        // skip splash after a watchdog recovery
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);   display.println(F("   Tachometer"));
    display.setCursor(0, 16);  display.println(F("  System Ready"));
    display.display();
    delay(800);
  }

  g_lastInitMs = millis();
  attachInterrupt(digitalPinToInterrupt(PULSE_PIN), onPulse, FALLING);

#if USE_WATCHDOG
  wdt_enable(WATCHDOG_TIMEOUT);
#endif
}

// =========================================================
// LOOP
// =========================================================
void loop() {
#if USE_WATCHDOG
  wdt_reset();
#endif

  Snap s;
  takeSnapshot(s);
  updateRpm(s);
  g_dispRpm = ((g_rpm + RPM_STEP / 2) / RPM_STEP) * RPM_STEP;

  serviceDisplay(s);
}

/*
  NOTES
  -----
  * Old-bootloader Nano clones: after a watchdog reset the old bootloader does not
    disable the WDT and the board can get stuck in a reset loop. If that happens,
    set USE_WATCHDOG to 0 (or flash Optiboot). Everything else still works.
  * Hardware matters as much as software for spark EMI:
      - 4.7k pull-ups on SDA/SCL, wires as short as possible, twisted/shielded
      - 100 nF + 10 uF decoupling at the OLED and at the Arduino 5 V pin
      - 22-100 ohm series resistors on SDA and SCL, ferrite bead on the OLED supply
      - RC / Schmitt-trigger filter after the optocoupler, common ground star point
      - keep I2C and the sensor wiring away from HT leads
*/
