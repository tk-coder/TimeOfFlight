#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L1X.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
VL53L1X sensor;

// --- Filter & display ---
float smoothDist = 0;
float lastSmooth = 0;
const float alpha = 0.5;   // EMA faktor
const int DEAD_BAND = 2;    // mm
float displayValue = 0;     // float för decimal vid hast

// --- Indikator ---
const int IND_X = 0;       // x-position
const int IND_W = 12;      // bredd på pil
const int MID_Y = 16;      // vertikal mitt

// --- Rörelse & hastighet ---
bool moving = false;
float startDist = 0;
unsigned long startTime = 0;

// --- Tid/distans ---
uint16_t lastDist = 0;
unsigned long lastTime = 0;

// --- Hastighetsvisning efter stopp ---
bool showSpeed = false;
float avgSpeed = 0;
unsigned long speedShowTime = 0;
const unsigned long SPEED_DISPLAY_MS = 2000; // ms

void setup() {
  Wire.begin();
  Wire.setClock(400000);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) for (;;);
  display.clearDisplay();
  display.display();

  if (!sensor.init()) {
    showError("VL53L1X ERROR");
    for (;;);
  }

  sensor.setDistanceMode(VL53L1X::Medium);
  sensor.setMeasurementTimingBudget(50000);
  sensor.startContinuous(50);

  lastTime = millis();
  lastDist = sensor.readRangeContinuousMillimeters();
}

void loop() {
  if (!sensor.dataReady()) return;

  sensor.read();
  uint16_t dist = sensor.ranging_data.range_mm;
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  // --- EMA distans ---
  if (smoothDist == 0) smoothDist = dist;
  float delta = dist - smoothDist;
  smoothDist = alpha * dist + (1 - alpha) * smoothDist;

  // --- Rå hastighet ---
  float rawSpeed = 0;
  if (dt > 0) rawSpeed = (float)(dist - lastDist) / dt;
  lastDist = dist;

  // --- Start/stoppdetektion baserat på EMA ---
  float deltaEMA = smoothDist - lastSmooth;
  lastSmooth = smoothDist;
  bool currentlyMoving = abs(deltaEMA) > DEAD_BAND;

  if (!moving && currentlyMoving) {
    moving = true;
    showSpeed = false;
    startDist = smoothDist;
    startTime = now;
  } else if (moving && !currentlyMoving) {
    moving = false;
    showSpeed = true;
    avgSpeed = (smoothDist - startDist) / ((now - startTime) / 1000.0);
    speedShowTime = now;
  }

  // --- Lås hastighet på display i SPEED_DISPLAY_MS ---
  if (showSpeed && (now - speedShowTime > SPEED_DISPLAY_MS)) {
    showSpeed = false;
  }

  // --- Värde att visa ---
  float valueToShow = showSpeed ? avgSpeed : smoothDist;

  // --- Deadband för display ---
  if (abs(valueToShow - displayValue) >= DEAD_BAND) {
    displayValue = valueToShow;

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);

    // --- Rita indikator (pil vid rörelse) ---
    if (currentlyMoving) {
      if (deltaEMA > DEAD_BAND) {
        // Uppåt-pil
        display.fillTriangle(IND_X, MID_Y, IND_X + IND_W, MID_Y, IND_X + IND_W / 2, MID_Y - 8, SSD1306_WHITE);
      } else if (deltaEMA < -DEAD_BAND) {
        // Neråt-pil
        display.fillTriangle(IND_X, MID_Y, IND_X + IND_W, MID_Y, IND_X + IND_W / 2, MID_Y + 8, SSD1306_WHITE);
      }
    }

    // --- Visa värde ---
    display.setTextSize(4);
    display.setCursor(IND_X + IND_W + 8, 0);
    if (showSpeed) {
      display.print(abs(valueToShow), 1); // hastighet med 1 decimal
    } else {
      display.print((int)valueToShow);   // distans
    }

    display.display();
  }
}

void showError(const char* msg) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(msg);
  display.display();
}
