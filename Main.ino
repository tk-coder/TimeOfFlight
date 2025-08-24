#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
VL53L0X sensor;

// --- Moving average buffer ---
const int AVG_SIZE = 5;
uint16_t readings[AVG_SIZE] = {0};
int indexAvg = 0;
uint32_t sum = 0;
int count = 0;

// --- Directions ---
enum Dir {STILL, UP, DOWN};
Dir direction = STILL;
Dir lastDirection = STILL;
unsigned long dirStartTime = 0;
const unsigned long DIR_HOLD_MS = 200;

// --- Movement tracking ---
bool moving = false;
unsigned long moveStartTime = 0;
uint16_t startDistance = 0;
float lastSpeed = 0;

// --- Additional: store measured distance after stop ---
int measuredDistance = 0;
bool showMeasuredDistance = false;

// --- Function: Read sensor with moving average ---
uint16_t readDistance() {
  uint16_t dist = sensor.readRangeSingleMillimeters();
  sum -= readings[indexAvg];
  readings[indexAvg] = dist;
  sum += dist;
  indexAvg = (indexAvg + 1) % AVG_SIZE;
  if (count < AVG_SIZE) count++;
  return sum / count;
}

// --- Function: Determine movement direction ---
Dir detectDirection(uint16_t avgDist) {
  Dir candidate = STILL;
  uint16_t lastSample = readings[(indexAvg + AVG_SIZE - 1) % AVG_SIZE];
  if (avgDist > lastSample + 5) candidate = UP;
  else if (avgDist + 5 < lastSample) candidate = DOWN;

  if (candidate != lastDirection) {
    if (dirStartTime == 0) dirStartTime = millis();
    else if (millis() - dirStartTime > DIR_HOLD_MS) {
      lastDirection = candidate;
      dirStartTime = 0;
    }
  } else dirStartTime = 0;
  return lastDirection;
}

// --- Function: Update movement state and speed ---
void updateMovement(uint16_t avgDist) {
  static unsigned long stillSince = 0;

  if (!moving && direction != STILL) {
    moving = true;
    moveStartTime = millis();
    startDistance = avgDist;
    lastSpeed = 0;
    showMeasuredDistance = false;
  }

  if (direction == STILL) {
    if (stillSince == 0) stillSince = millis();
    if (moving && millis() - stillSince > 500) {
      moving = false;
      unsigned long dt = millis() - moveStartTime;
      int dd = avgDist - startDistance;
      lastSpeed = (float)dd * 1000.0 / dt;
      measuredDistance = dd;         // store measured distance
      showMeasuredDistance = true;   // enable display
    }
  } else stillSince = 0;
}

// --- Function: Display distance and speed on OLED ---
void updateDisplay(uint16_t avgDist) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0,0);

  // Show measured distance if stopped, else rolling distance
  if (showMeasuredDistance) {
    display.print(measuredDistance); 
    display.print(" mm");
  } else {
    display.print(avgDist);
    display.print(" mm");
  }

  // Arrow for motion
  display.setCursor(100,0);
  if (direction == UP) display.print((char)24);
  else if (direction == DOWN) display.print((char)25);
  else display.print((char)247);

  // Row 2: speed after stop
  display.setTextSize(2);
  display.setCursor(0,18);
  if (!moving) {
    display.print(lastSpeed,1);
    display.print(" mm/s");
  } else display.print("          "); // blank row while moving

  display.display();
}

void setup() {
  Wire.begin();
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) while (1);
  display.clearDisplay(); display.display();

  sensor.setTimeout(500);
  if (!sensor.init()) while (1);
}

void loop() {
  uint16_t avgDist = readDistance();
  direction = detectDirection(avgDist);
  updateMovement(avgDist);
  updateDisplay(avgDist);
  delay(50);
}
