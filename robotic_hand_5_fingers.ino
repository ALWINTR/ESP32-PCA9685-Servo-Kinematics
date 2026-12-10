/*
 * 5-Finger Robotic Hand Controller (Tailored for SG90 Micro Servos)
 * Controller: Arduino + PCA9685 (I2C)
 * 
 * Channels:
 *   Ch 0: Thumb
 *   Ch 1: Index
 *   Ch 2: Middle
 *   Ch 3: Ring
 *   Ch 4: Pinky
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Calibrated pulse counts specifically for SG90 micro servos at 50Hz:
// Generic SG90 pulse range: ~550us (0 deg) to ~2400us (180 deg)
#define SG90_MIN_PULSE 125 // ~600 microseconds (prevents hitting hard stops)
#define SG90_MAX_PULSE 500 // ~2440 microseconds (prevents hitting hard stops)
#define SERVO_FREQ     50  // 50Hz standard update rate

// Finger Channel Mapping
#define THUMB  0
#define INDEX  1
#define MIDDLE 2
#define RING   3
#define PINKY  4

// Robotic Hand Finger Angles (Adjust according to string tension)
const int FINGER_OPEN  = 10;   // Extended / relaxed
const int FINGER_CLOSE = 150;  // Curled / fist (safe for SG90 plastic gears)

// Array tracking current angles for smooth transitions
int currentAngles[5] = { FINGER_OPEN, FINGER_OPEN, FINGER_OPEN, FINGER_OPEN, FINGER_OPEN };

// Direct angle setter
void setFingerAngleImmediate(uint8_t finger, int angle) {
  angle = constrain(angle, 0, 180);
  int pulse = map(angle, 0, 180, SG90_MIN_PULSE, SG90_MAX_PULSE);
  pwm.setPWM(finger, 0, pulse);
  currentAngles[finger] = angle;
}

// Smooth transition function (prevents snapping strings & stripping SG90 gears)
void moveHandSmooth(int thumbAngle, int indexAngle, int midAngle, int ringAngle, int pinkyAngle, int speedDelay = 8) {
  int target[5] = { thumbAngle, indexAngle, midAngle, ringAngle, pinkyAngle };
  
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < 5; i++) {
      if (currentAngles[i] < target[i]) {
        currentAngles[i]++;
        setFingerAngleImmediate(i, currentAngles[i]);
        moving = true;
      } else if (currentAngles[i] > target[i]) {
        currentAngles[i]--;
        setFingerAngleImmediate(i, currentAngles[i]);
        moving = true;
      }
    }
    delay(speedDelay); // Speed control: 5ms (fast) to 15ms (slow/gentle)
  }
}

// ---------------- GESTURES ----------------

void openHand() {
  Serial.println("Gesture: OPEN HAND");
  moveHandSmooth(FINGER_OPEN, FINGER_OPEN, FINGER_OPEN, FINGER_OPEN, FINGER_OPEN);
}

void closeFist() {
  Serial.println("Gesture: CLOSED FIST");
  moveHandSmooth(FINGER_CLOSE, FINGER_CLOSE, FINGER_CLOSE, FINGER_CLOSE, FINGER_CLOSE);
}

void thumbsUp() {
  Serial.println("Gesture: THUMBS UP");
  moveHandSmooth(FINGER_OPEN, FINGER_CLOSE, FINGER_CLOSE, FINGER_CLOSE, FINGER_CLOSE);
}

void peaceSign() {
  Serial.println("Gesture: PEACE SIGN");
  moveHandSmooth(FINGER_CLOSE, FINGER_OPEN, FINGER_OPEN, FINGER_CLOSE, FINGER_CLOSE);
}

void pointFinger() {
  Serial.println("Gesture: POINTING");
  moveHandSmooth(FINGER_CLOSE, FINGER_OPEN, FINGER_CLOSE, FINGER_CLOSE, FINGER_CLOSE);
}

void rockOn() {
  Serial.println("Gesture: ROCK ON");
  moveHandSmooth(FINGER_CLOSE, FINGER_OPEN, FINGER_CLOSE, FINGER_CLOSE, FINGER_OPEN);
}

void okSign() {
  Serial.println("Gesture: OK SIGN");
  // Thumb and index touching (curled), other 3 fingers open
  moveHandSmooth(FINGER_CLOSE, FINGER_CLOSE, FINGER_OPEN, FINGER_OPEN, FINGER_OPEN);
}

void setup() {
  Serial.begin(115200);
  Serial.println("SG90 5-Finger Robotic Hand Initializing...");

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);

  delay(500);

  // Initialize fingers to open position
  for (int i = 0; i < 5; i++) {
    setFingerAngleImmediate(i, FINGER_OPEN);
  }
  Serial.println("Hand ready! Running gestures...");
  delay(1500);
}

void loop() {
  openHand();
  delay(1500);

  closeFist();
  delay(1500);

  thumbsUp();
  delay(1500);

  peaceSign();
  delay(1500);

  pointFinger();
  delay(1500);

  okSign();
  delay(1500);

  rockOn();
  delay(1500);
}
