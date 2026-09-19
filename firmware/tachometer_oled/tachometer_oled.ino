#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =========================================================
// OLED SETUP
// =========================================================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 32
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

#define BAR_X      12
#define BAR_Y      20
#define BAR_WIDTH  104
#define BAR_HEIGHT 8

// =========================================================
// PULSE / RPM MEASUREMENT (from ignition coil via optocoupler)
// =========================================================
volatile unsigned long pulseCount = 0;
unsigned long lastCalcTime = 0;

const int calcWindow = 500;          // ms window for RPM calc
const float pulsesPerRev = 1.5;      // pulses per crank revolution (Maruti 800 wasted-spark style)

unsigned int currentRpm = 0;

// =========================================================
// Full dashboard draw: RPM text + bar graph
// =========================================================
void drawDashboard(unsigned int rpm) {
  display.clearDisplay();

  // ---- RPM Text ----
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("RPM:");

  display.setTextSize(2);
  display.setCursor(32, 0);
  display.print(rpm);

  // ---- Scale endpoints ----
  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print("0");
  display.setCursor(118, 24);
  display.print("8");

  // ---- Bar outline ----
  display.drawRect(BAR_X, BAR_Y, BAR_WIDTH, BAR_HEIGHT, SSD1306_WHITE);

  // ---- Tick marks ----
  for (int i = 0; i <= 4; i++) {
    int x = BAR_X + (BAR_WIDTH * i) / 4;
    display.drawFastVLine(x, BAR_Y - 2, 2, SSD1306_WHITE);
    if (i < 4) {
      display.setCursor(x + 1, 12);
      display.print(i * 2);
    }
  }

  // ---- Filled bar (redline stripes above 80%) ----
  int fill = map(rpm, 0, 8000, 0, BAR_WIDTH - 2);
  fill = constrain(fill, 0, BAR_WIDTH - 2);
  for (int x = 0; x < fill; x++) {
    if (x > (BAR_WIDTH - 2) * 0.80) {
      if (x % 2 == 0)
        display.drawFastVLine(BAR_X + 1 + x, BAR_Y + 1, BAR_HEIGHT - 2, SSD1306_WHITE);
    } else {
      display.drawFastVLine(BAR_X + 1 + x, BAR_Y + 1, BAR_HEIGHT - 2, SSD1306_WHITE);
    }
  }

  display.display();
}

// =========================================================
// Interrupt: counts one pulse per falling edge from the
// optocoupler on the ignition coil signal
// =========================================================
void countPulse() {
  pulseCount++;
}

// =========================================================
// SETUP
// =========================================================
void setup() {
  Serial.begin(9600);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    while (1); // halt if the OLED isn't found
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("   Tachometer");
  display.setCursor(0, 16);
  display.println("  System Ready");
  display.display();
  delay(1000);
  display.clearDisplay();
  display.display();

  pinMode(2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), countPulse, FALLING);
}

// =========================================================
// LOOP
// =========================================================
void loop() {
  unsigned long currentTime = millis();

  // ---- Recalculate RPM every calcWindow ms and redraw ----
  if (currentTime - lastCalcTime >= calcWindow) {
    noInterrupts();
    unsigned long pulsesThisWindow = pulseCount;
    pulseCount = 0;
    interrupts();

    currentRpm = ((pulsesThisWindow * (1000.0 / calcWindow)) / pulsesPerRev) * 60.0;

    drawDashboard(currentRpm);

    lastCalcTime = currentTime;
  }
}
