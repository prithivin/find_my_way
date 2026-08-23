#include <Arduino_RouterBridge.h>
#include "DFRobot_BNO055.h"
#include "Wire.h"

#define Wire Wire2

typedef DFRobot_BNO055_IIC    BNO;

bool imu_ready = false;

// --- DYNAMIC TRACKING STATE VARIABLES ---
unsigned int stepCount = 0;
float posX = 0.0;
float posY = 0.0;
float prevHeading = 0.0;
float filteredAMag = 0.0; 

// --- ACCURACY FILTER CONFIGURATIONS ---
const float alpha = 0.15;                 // EMA Filter weight (15% new data, 85% history)
const float stepThreshold = 220.0;        // Minimum vertical mg spike to queue a stride
const float hysteresisMargin = 40.0;      // Noise rejection zone buffer in mg
const unsigned long debounceTime = 420;   // Prevents step-double-triggers (ms)
const float spinHeadingThreshold = 2.0;   // Turning rate threshold per loop
const unsigned long turnLockoutDuration = 350; // Post-turn sensor settling time (ms)

unsigned long lastStepTime = 0;
unsigned long lastTurnTime = 0; 
unsigned long lastHeadingUpdateTime = 0;
const unsigned long headingWindowMs = 90; // Evaluates spins over 90ms window (~3 loops)
bool peakDetected = false;

// --- KIM STRIDE ESTIMATION CONFIGURATIONS ---
const float kKim = 0.85;             // Master Distance Scale Factor (Tweak to scale your map meters)
float strideAccelSum = 0.0;          // Accumulator for stride energy
unsigned int strideSampleCount = 0;    // Tracks loop cycles within a single step

// Ensure cbrt() is available (included natively in math.h via Arduino.h)

// --- CHEST-SWAY SMOOTHING CACHE ---
float headingSum = 0.0;
int headingSampleCount = 0;

// =========================================================================
// CRITICAL MAP ALIGNMENT CONFIGURATION
// =========================================================================
// Difference in degrees between true magnetic North and your SVG map's 'Up' axis.
// Tweak this value (0.0 to 360.0) until walking straight matches your display.
const float MAP_ORIENTATION_OFFSET_DEG = 340.0; 

enum MovementState {
    STATIC,
    SPINNING_IN_PLACE,
    WALKING
};

class MyCalibratedBNO : public BNO {
public:
  MyCalibratedBNO(TwoWire *pWire, uint8_t iicAddr) : BNO(pWire, iicAddr) {}
  void publicReadReg(uint8_t reg, uint8_t *pBuf, uint8_t len) { this->readReg(reg, pBuf, len); }
  void publicWriteReg(uint8_t reg, uint8_t *pBuf, uint8_t len) { this->writeReg(reg, pBuf, len); }
};

MyCalibratedBNO *bno = nullptr;
MyCalibratedBNO::sAxisAnalog_t   sAccAnalog;
MyCalibratedBNO::sEulAnalog_t    sEulAnalog;

int get_mcu_status() { return 1; }
float root4(float value) { return (value <= 0.0) ? 0.0 : sqrt(sqrt(value)); }

float getHeadingDelta(float current, float previous) {
    float diff = current - previous + 180.0;
    while (diff < 0)   diff += 360.0;
    while (diff >= 360.0) diff -= 360.0;
    return abs(diff - 180.0);
}

bool waitForLinux() {
  unsigned long start = millis();
  while (!Bridge.call("echo", "test").result()) {
    if (millis() - start > 10000) { return false; }
    delay(200);
  }
  return true; 
}

void setup() {
  Bridge.begin();
  Monitor.begin();
  waitForLinux();
  
  Wire.begin(); 
  delay(100);

  bno = new MyCalibratedBNO(&Wire2, 0x28);
  if (bno->begin() != MyCalibratedBNO::eStatusOK) { while (1); }

  bno->setOprMode(MyCalibratedBNO::eOprModeNdof); 
  delay(50);

  Bridge.provide("get_mcu_status", get_mcu_status);
  Bridge.provide("read_buffered_array", read_buffered_array);
  Bridge.provide_safe("apply_stored_calibration", apply_stored_calibration);
  delay(50);
}

bool apply_stored_calibration(String csvData) {
  uint8_t rawOffsets[22] = {0};
  int idx = 0; int start = 0;
  for (unsigned int i = 0; i < csvData.length(); i++) {
    if (csvData.charAt(i) == ',' || i == csvData.length() - 1) {
      String segment = (i == csvData.length() - 1) ? csvData.substring(start) : csvData.substring(start, i);
      rawOffsets[idx++] = (uint8_t)segment.toInt();
      start = i + 1;
      if (idx >= 22) break;
    }
  }
  bno->setOprMode(MyCalibratedBNO::eOprModeConfig);
  delay(100);
  for (int i = 0; i < 11; i++) {
    uint8_t startReg = 0x55 + (i * 2);
    bno->publicWriteReg(startReg, &rawOffsets[i * 2], 2);
    delay(5); 
  }
  delay(200);
  bno->setOprMode(MyCalibratedBNO::eOprModeNdof);
  delay(200);
  imu_ready = true;
  return true;
} 

String read_buffered_array() {
  float sensor_data[4] = { (float)stepCount, posX, posY, sEulAnalog.head };
  String result = "";
  for (int i = 0; i < 4; i++) {
    result += String(sensor_data[i], 2);
    if (i < 3) result += ",";
  }
  return result;
}

void loop() {
  // MUST RUN UNINTERRUPTED: Clears the internal RPC transport layer
  Bridge.update();

  if(imu_ready) {
    sAccAnalog = bno->getAxis(MyCalibratedBNO::eAxisLia);    // Read horizontal linear acceleration
    sEulAnalog = bno->getEul();                             // Read Euler angles (Heading/Yaw)
    
    MovementState state = STATIC;
    unsigned long currentTime = millis();

    // 1. Calculate raw acceleration magnitude (Result is in mg)
    float rawAMag = sqrt(sAccAnalog.x * sAccAnalog.x + 
                         sAccAnalog.y * sAccAnalog.y + 
                         sAccAnalog.z * sAccAnalog.z);

    // 2. Apply Exponential Moving Average (EMA) Low-Pass Filter
    filteredAMag = (alpha * rawAMag) + ((1.0 - alpha) * filteredAMag);

    // 3. CONTINUOUS ACTIVE SMOOTHING (Runs every loop iteration)
    // Accumulate horizontal linear acceleration energy over the stride duration
    strideAccelSum += sqrt(sAccAnalog.x * sAccAnalog.x + sAccAnalog.y * sAccAnalog.y);
    strideSampleCount++;

    // Accumulate headings continuously to smooth out walking torso sway
    headingSum += sEulAnalog.head;
    headingSampleCount++;

    // 4. Sliding Heading Window for Spin-In-Place Tracking
    float headingDiff = getHeadingDelta(sEulAnalog.head, prevHeading);
    if (currentTime - lastHeadingUpdateTime >= headingWindowMs) {
        prevHeading = sEulAnalog.head; 
        lastHeadingUpdateTime = currentTime;
    }

    // Evaluate active spin triggers
    if (headingDiff > 4.5) {
        lastTurnTime = currentTime; 
        state = SPINNING_IN_PLACE;
        peakDetected = false;       
        // Reset buffers to prevent turning noise from being saved as step data
        headingSum = 0; headingSampleCount = 0;
        strideAccelSum = 0.0; strideSampleCount = 0;
    }

    // Maintain Spin State Lockout during the post-turn cooldown window
    if (currentTime - lastTurnTime < turnLockoutDuration) {
        state = SPINNING_IN_PLACE; 
        peakDetected = false;       
        headingSum = 0; headingSampleCount = 0;
        strideAccelSum = 0.0; strideSampleCount = 0;
    }

    // 5. Safe Zone Step Processing (Only active if completely clear of rotations)
    if (state != SPINNING_IN_PLACE) {
      
      // Condition A: Peak crossed (Step initiation queued)
      if (filteredAMag > stepThreshold && !peakDetected) {
        if (currentTime - lastStepTime > debounceTime) {
          peakDetected = true; 
        }
      }

      // Condition B: Step completed (Execute spatial coordinates projection)
      if (filteredAMag < (stepThreshold - hysteresisMargin) && peakDetected) { 
        stepCount++; 
        
        // --- KIM ALGORITHM STEP-LENGTH ENGINE ---
        // 1. Calculate raw Kim stride from sensor energy
        float meanAccelG = (strideAccelSum / strideSampleCount) / 1000.0; 
        float rawKimStride = kKim * cbrt(meanAccelG);
        
        // 2. NEW ADAPTIVE BLENDING: Protects against random over/undershoots
        // Blends 65% of a fixed, calibrated adult baseline stride (0.70m) 
        // with 35% of the dynamic sensor data.
        float baselineStride = 0.70; // Your actual physical average step length in meters
        float calculatedStride = (0.65 * baselineStride) + (0.35 * rawKimStride);
        
        // 3. Keep your updated strict constraints
        if (calculatedStride < 0.50) calculatedStride = 0.50;
        if (calculatedStride > 1.15) calculatedStride = 1.15; // Tightened from 1.25 to prevent overshoots


        // --- TORSO-SWAY HEADING SMOOTHER ---
        // Use the mathematical average heading tracked during this step's loop duration
        float averageHeading = headingSum / headingSampleCount;

        // --- ADVANCED COORDINATE TRANSFORMATION MATRIX ---
        // Inject orientation baseline alignment (Maps positive X vector directly to South)
        float alignedHeading = averageHeading + MAP_ORIENTATION_OFFSET_DEG;
        float headingRad = alignedHeading * (PI / 180.0);
        
        // Standardized Right-Handed mathematical projection format.
        // Frontend standardization transforms handle visual inversions seamlessly!
        posX += calculatedStride * cos(headingRad);
        posY += calculatedStride * sin(headingRad);
  
        // Flush structural cache buffers to reset system for the next stride frame
        lastStepTime = currentTime;
        peakDetected = false; 
        strideAccelSum = 0.0;
        strideSampleCount = 0;
        headingSum = 0.0;
        headingSampleCount = 0;
      }
    }
  }
}

