#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
VL53L0X sensor;

// --- Moving average buffer ---
// Stores the last N sensor readings for smoothing
const int AVG_SIZE = 5;
uint16_t readings[AVG_SIZE] = {0};
int indexAvg = 0;       // current index in the circular buffer
uint32_t sum = 0;       // sum of last N readings for fast average
int count = 0;          // number of readings collected so far (<= AVG_SIZE)

// --- Directions ---
enum Dir {STILL, UP, DOWN};
Dir direction = STILL;        // current direction (filtered)
Dir lastDirection = STILL;    // last confirmed direction
unsigned long dirStartTime = 0;  // time candidate direction was first observed
const unsigned long DIR_HOLD_MS = 200; // min time to confirm a direction change

// --- Movement tracking ---
bool moving = false;           // true while object is moving
unsigned long moveStartTime = 0; // millis() at movement start
uint16_t startDistance = 0;     // distance at movement start
float lastSpeed = 0;            // speed in mm/s (positive = up, negative = down)

// --- Function: Read sensor with moving average ---
// Reads distance from VL53L0X and returns a smoothed value
// Uses a simple circular buffer to compute average over last AVG_SIZE readings
uint16_t readDistance() {
  uint16_t dist = sensor.readRangeSingleMillimeters();

  // Update circular buffer and sum for moving average
  sum -= readings[indexAvg];   // remove oldest reading
  readings[indexAvg] = dist;   // store new reading
  sum += dist;                 // update sum
  indexAvg = (indexAvg + 1) % AVG_SIZE;

  if (count < AVG_SIZE) count++;  // track number of readings collected
  return sum / count;              // return average
}

// --- Function: Determine movement direction ---
// Computes candidate direction based on change in distance
// Uses a deadband to ignore small fluctuations
// Implements time-based filtering: direction must persist for DIR_HOLD_MS to be confirmed
Dir detectDirection(uint16_t avgDist) {
  Dir candidate = STILL;
  uint16_t lastSample = readings[(indexAvg + AVG_SIZE - 1) % AVG_SIZE];

  if (avgDist > lastSample + 5) candidate = UP;   // object moved away
  else if (avgDist + 5 < lastSample) candidate = DOWN; // object moved closer

  // Time-based filtering to avoid jitter
  if (candidate != lastDirection) {
    if (dirStartTime == 0) dirStartTime = millis(); // first observation
    else if (millis() - dirStartTime > DIR_HOLD_MS) {
      lastDirection = candidate; // confirm new direction
      dirStartTime = 0;
    }
  } else dirStartTime = 0; // reset if direction is stable

  return lastDirection;
}

// --- Function: Update movement state and speed ---
// Detects start and stop of motion
// When motion stops, computes speed based on distance delta and elapsed time
void updateMovement(uint16_t avgDist) {
  static unsigned long stillSince = 0; // time object has been still

  // Start of movement
  if (!moving && direction != STILL) {
    moving = true;
    moveStartTime = millis();   // record movement start time
    startDistance = avgDist;    // record starting distance
    lastSpeed = 0;              // reset speed
  }

  // Detect stop after being still for >500 ms
  if (direction == STILL) {
    if (stillSince == 0) stillSince = millis(); // mark still time
    if (moving && millis() - stillSince > 500) {
      moving = false;
      unsigned long dt = millis() - moveStartTime; // duration of movement
      int dd = avgDist - startDistance;           // distance traveled
      lastSpeed = (float)dd * 1000.0 / dt;       // speed in mm/s (signed)
    }
  } else stillSince = 0; // reset still timer if object moves
}

// --- Function: Display distance and speed on OLED ---
// Shows current distance and direction arrow
// Displays speed after object has stopped
void updateDisplay(uint16_t avgDist) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Row 1: Distance in mm
  display.setTextSize(2);
  display.setCursor(0,0);
  display.print(avgDist);
  display.print(" mm");

  // Row 1: Direction arrow
  display.setCursor(100,0);
  if (direction == UP) display.print((char)24);    // ↑
  else if (direction == DOWN) display.print((char)25); // ↓
  else display.print((char)247);                   // ≈ (still)

  // Row 2: Speed (only after stopping)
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

  // Initialize OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    while (1); // hang if display not found
  }
  display.clearDisplay();
  display.display();

  // Initialize VL53L0X sensor
  sensor.setTimeout(500);
  if (!sensor.init()) {
    while (1); // hang if sensor not found
  }
}

void loop() {
  uint16_t avgDist = readDistance();       // read smoothed distance
  direction = detectDirection(avgDist);    // update movement direction
  updateMovement(avgDist);                 // detect start/stop and compute speed
  updateDisplay(avgDist);                  // update OLED display

  delay(50); // ~20 Hz refresh rate
}
