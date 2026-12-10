#include <Arduino.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>

// =============================================================================
// 1. WiFi Configuration
// =============================================================================
const char* AP_SSID = "ESP32-3Servo-Control";
const char* AP_PASS = "12345678";

static WiFiMulti wifiMulti;
static WebServer server(80);
static Preferences prefs;

// =============================================================================
// 2. Hardware Setup & PCA9685 Configuration
// =============================================================================
#define PIN_I2C_SDA         21
#define PIN_I2C_SCL         22
#define PCA9685_I2C_ADDR    0x40
#define SERVO_FREQ_HZ       50

#define SG90_MIN_PULSE      110 // ~540us (0 deg for MG995)
#define SG90_MAX_PULSE      510 // ~2490us (180 deg for MG995)

// Channels on PCA9685
#define CH_SERVO_1          0   // Servo 1 (Disabled)
#define CH_SERVO_2_KNEE     1   // Servo 2 (MG995 180 deg Servo)
#define CH_SERVO_3_A        2   // Servo 3 (Disabled)
#define CH_SERVO_3_B        12  // Servo 3 (Disabled)
#define CH_SERVO_4          3   // Servo 4 (Hand Servo - PCA9685 Ch 3)

// Dynamic Customizable Limits & Angles (Two-Step: Fwd 84->71->73, Back 71->84->79, Current 75)
float s2MinLimit       = 70.0f;  // Lower limit
float s2MaxLimit       = 85.0f;  // Upper limit
float s2BackwardPeak   = 84.0f;  // Backward peak (84 deg)
float s2BackwardTarget = 79.0f;  // Backward settle target (79 deg)
float s2ForwardPeak    = 71.0f;  // Forward peak (71 deg)
float s2ForwardTarget  = 73.0f;  // Forward settle target (73 deg)
unsigned long strokeDurationMs = 700; // 0.5s duration

float s4ForwardPeak    = 85.0f;  // Servo 4 Forward Peak (85 deg)
float s4BackwardPeak   = 71.0f;  // Servo 4 Backward Peak (71 deg)

// Servo 4 Smooth Trajectory Engine (Zero-Jerk Quintic)
bool s4Moving          = false;
unsigned long s4StartTime = 0;
unsigned long s4DurationMs = 1200; // Slow, smooth, gentle 1.2s like Servo 2
float s4StartAngle     = 75.0f;
float s4TargetAngle    = 75.0f;

int homeAngle1 = 94;
int homeAngle2 = 75; // Home & Current position at 75 deg
int homeAngle3 = 74;
int homeAngle4 = 75; // Home position for Servo 4 (Hand at 75 deg)

float currentAngleFloat1 = 94.0f;
float currentAngleFloat2 = 75.0f;
float currentAngleFloat3 = 74.0f;
float currentAngleFloat4 = 75.0f;

int currentAngle1 = 94;
int currentAngle2 = 75;
int currentAngle3 = 74;
int currentAngle4 = 75;

// Motion Modes (STRICT: ONLY SERVO 2 MOVES)
enum MotionMode { 
  MODE_IDLE = 0, 
  MODE_KNEE_ONCE = 1,
  MODE_KNEE_AUTO = 2,
  MODE_PLAY_SEQUENCE = 3,
  MODE_MOVE_TO_TARGET = 4,
  MODE_FORWARD_TWO_STEP = 5,
  MODE_BACKWARD_TWO_STEP = 6
};

int activeMode       = MODE_IDLE;
int motionPhase      = 0;
float targetAngleMove = 90.0f;
float startAngleMove  = 71.0f;

// Trajectory Timing
unsigned long strokeStartTime  = 0;
unsigned long holdDurationMs   = 250;
unsigned long peakDwellMs   = 60;   // 60ms anti-jerk peak settling dwell  // 250ms cushion hold at limits
unsigned long pauseStartTime   = 0;
unsigned long lastStepTime     = 0;

// Record & Play Sequence Parameters
#define MAX_WAYPOINTS 64
float seqPoints[MAX_WAYPOINTS];
int seqCount           = 0;
int seqIndex           = 0;
bool seqLoop           = false;
unsigned long wpDurationMs = 2000;
float wpStartAngle     = 71.0f;
float wpTargetAngle    = 71.0f;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_I2C_ADDR);

// Quintic smoothstep C^2 continuous: zero jerk, zero starting/ending acceleration
inline float quinticSmoothstep(float u) {
  if (u <= 0.0f) return 0.0f;
  if (u >= 1.0f) return 1.0f;
  return u * u * u * (u * (u * 6.0f - 15.0f) + 10.0f);
}

// Sub-degree float angle to 12-bit PCA9685 pulse
void setServoAngleFloat(uint8_t channel, float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  float pulse = (float)SG90_MIN_PULSE + (angle / 180.0f) * (float)(SG90_MAX_PULSE - SG90_MIN_PULSE);
  pwm.setPWM(channel, 0, (uint16_t)round(pulse));
}

// =============================================================================
// 2D Closed-Form Inverse Kinematics Engine (Link lengths in cm)
// =============================================================================
#define LINK_THIGH_L1_CM    5.00f  // Thigh link length (cm)
#define LINK_SHIN_L2_CM     5.70f  // Shin link length (cm)
#define NOMINAL_STANCE_Z_CM 10.00f // Nominal stance height (cm)

void setServo2(float angle);

float current_x_cm = 0.0f;
float current_z_cm = NOMINAL_STANCE_Z_CM;

float solveIKKneeDeg(float x_cm, float z_cm) {
  if (z_cm < 1.0f) z_cm = 1.0f;
  float z2 = sqrtf(x_cm * x_cm + z_cm * z_cm);
  const float maxReach = (LINK_THIGH_L1_CM + LINK_SHIN_L2_CM) - 0.002f;
  const float minReach = fabsf(LINK_SHIN_L2_CM - LINK_THIGH_L1_CM) + 0.002f;
  z2 = constrain(z2, minReach, maxReach);

  float val2 = constrain((sq(LINK_THIGH_L1_CM) + sq(LINK_SHIN_L2_CM) - sq(z2)) /
                         (2.0f * LINK_THIGH_L1_CM * LINK_SHIN_L2_CM), -1.0f, 1.0f);
  float kneeRad = (float)M_PI - acosf(val2);
  return kneeRad * (180.0f / (float)M_PI);
}

float getNominalKneeDeg() {
  static float nom = 0.0f;
  if (nom == 0.0f) {
    nom = solveIKKneeDeg(0.0f, NOMINAL_STANCE_Z_CM);
  }
  return nom;
}

float ikToServo2Angle(float x_cm, float z_cm) {
  float deltaKnee = solveIKKneeDeg(x_cm, z_cm) - getNominalKneeDeg();
  float angle = (float)homeAngle2 + deltaKnee;
  return constrain(angle, s2MinLimit, s2MaxLimit);
}

void setServo2IK(float x_cm, float z_cm) {
  current_x_cm = x_cm;
  current_z_cm = z_cm;
  float targetAngle = ikToServo2Angle(x_cm, z_cm);
  setServo2(targetAngle);
}

void setServo1(float angle) {
  // Servo 1 disabled - no PWM instructions sent
  currentAngleFloat1 = angle;
  currentAngle1 = (int)round(angle);
  pwm.setPWM(CH_SERVO_1, 0, 0);
}

void setServo2(float angle) {
  currentAngleFloat2 = constrain(angle, s2MinLimit, s2MaxLimit);
  currentAngle2 = (int)round(currentAngleFloat2);
  setServoAngleFloat(CH_SERVO_2_KNEE, currentAngleFloat2);
}

void setServo3(float angle) {
  // Servo 3 disabled - no PWM instructions sent
  currentAngleFloat3 = angle;
  currentAngle3 = (int)round(angle);
  pwm.setPWM(CH_SERVO_3_A, 0, 0);
  pwm.setPWM(CH_SERVO_3_B, 0, 0);
}

void setServo4(float angle) {
  currentAngleFloat4 = constrain(angle, 0.0f, 180.0f);
  currentAngle4 = (int)round(currentAngleFloat4);
  setServoAngleFloat(CH_SERVO_4, currentAngleFloat4);
}

void smoothMoveServo4(float targetAngle, unsigned long durationMs = 700) {
  s4StartAngle = currentAngleFloat4;
  s4TargetAngle = constrain(targetAngle, 0.0f, 180.0f);
  s4DurationMs = (durationMs >= 100) ? durationMs : 700;
  s4StartTime = millis();
  s4Moving = true;
}

// Anti-Jerk Smooth Output: Direct target without artificial kick or delay
void setServo2WithDither(float targetAngle) {
  setServo2(targetAngle);
}

void lockServosAtHome() {
  // Servos 1 & 3 disabled - keep 0 PWM
  pwm.setPWM(CH_SERVO_1, 0, 0);
  pwm.setPWM(CH_SERVO_3_A, 0, 0);
  pwm.setPWM(CH_SERVO_3_B, 0, 0);
}

void applyHome() {
  activeMode = MODE_IDLE;
  // Servo 2 & Servo 4 to home; Servos 1 & 3 disabled (no instructions)
  pwm.setPWM(CH_SERVO_1, 0, 0);
  setServo2((float)homeAngle2);
  setServo4((float)homeAngle4);
  pwm.setPWM(CH_SERVO_3_A, 0, 0);
  pwm.setPWM(CH_SERVO_3_B, 0, 0);
}

// =============================================================================
// 3. Web UI (HTML / CSS / JS) - Pure Servo 2 Precision Studio
// =============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
  <meta http-equiv="Cache-Control" content="no-cache, no-store, must-revalidate">
  <title>Servo 2 Motion &amp; IK Studio</title>
  <style>
    :root {
      --bg: #090d16;
      --card-bg: rgba(16, 22, 36, 0.95);
      --card-border: #1e293b;
      --text: #f8fafc;
      --muted: #94a3b8;
      --cyan: #06b6d4;
      --emerald: #10b981;
      --amber: #f59e0b;
      --rose: #f43f5e;
      --indigo: #6366f1;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; }
    body {
      background: var(--bg);
      color: var(--text);
      min-height: 100vh;
      display: flex;
      flex-direction: column;
      align-items: center;
      padding: 16px;
    }
    .container {
      width: 100%;
      max-width: 480px;
      display: flex;
      flex-direction: column;
      gap: 16px;
    }
    header {
      text-align: center;
      padding: 6px 0;
    }
    .badge-strip {
      display: flex;
      justify-content: center;
      gap: 6px;
      margin-bottom: 8px;
      flex-wrap: wrap;
    }
    .badge {
      font-size: 0.70rem;
      font-weight: 700;
      letter-spacing: 0.04em;
      text-transform: uppercase;
      padding: 3px 9px;
      border-radius: 9999px;
      border: 1px solid var(--card-border);
      background: rgba(255,255,255,0.03);
    }
    .title {
      font-size: 1.4rem;
      font-weight: 800;
      letter-spacing: -0.02em;
      background: linear-gradient(135deg, #fff 40%, var(--cyan));
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
    }
    .subtitle {
      font-size: 0.78rem;
      color: var(--muted);
      margin-top: 3px;
    }
    .card {
      background: var(--card-bg);
      border: 1px solid var(--card-border);
      border-radius: 16px;
      padding: 16px;
      box-shadow: 0 10px 25px -5px rgba(0, 0, 0, 0.4);
    }
    .section-title {
      font-size: 0.72rem;
      font-weight: 700;
      text-transform: uppercase;
      letter-spacing: 0.06em;
      color: var(--muted);
      margin-bottom: 12px;
      display: flex;
      justify-content: space-between;
      align-items: center;
    }

    /* IK DUAL HERO DISPLAY */
    .hero-display {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 12px;
      text-align: center;
      padding: 12px 8px;
    }
    .hero-stat {
      display: flex;
      flex-direction: column;
      align-items: center;
    }
    .stat-label {
      font-size: 0.75rem;
      font-weight: 700;
      color: var(--muted);
      text-transform: uppercase;
      letter-spacing: 0.05em;
    }
    .stat-val {
      font-size: 2.6rem;
      font-weight: 900;
      letter-spacing: -0.03em;
      line-height: 1.1;
      color: var(--cyan);
      text-shadow: 0 0 25px rgba(6, 182, 212, 0.35);
    }
    .stat-val.x-val {
      color: #38bdf8;
      text-shadow: 0 0 25px rgba(56, 189, 248, 0.35);
    }
    .stat-unit {
      font-size: 0.75rem;
      color: var(--muted);
      font-weight: 600;
    }

    /* MOTION BUTTONS */
    .motion-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 12px;
    }
    .btn-motion {
      padding: 18px 12px;
      border: none;
      border-radius: 14px;
      font-size: 1.05rem;
      font-weight: 800;
      cursor: pointer;
      color: #fff;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 4px;
      transition: transform 0.08s ease, filter 0.15s ease;
      box-shadow: 0 6px 16px rgba(0,0,0,0.3);
      text-align: center;
      line-height: 1.2;
    }
    .btn-motion:active { transform: scale(0.96); }
    .btn-fwd {
      background: linear-gradient(135deg, #059669, #10b981);
      box-shadow: 0 4px 18px rgba(16, 185, 129, 0.3);
    }
    .btn-fwd:hover { filter: brightness(1.1); }
    .btn-back {
      background: linear-gradient(135deg, #d97706, #f59e0b);
      box-shadow: 0 4px 18px rgba(245, 158, 11, 0.3);
    }
    .btn-back:hover { filter: brightness(1.1); }
    .step-sub {
      font-size: 0.70rem;
      font-weight: 600;
      opacity: 0.9;
    }

    /* PROMINENT HOLD POSITION BUTTON */
    .btn-hold {
      width: 100%;
      margin-top: 12px;
      padding: 16px 12px;
      background: linear-gradient(135deg, #4f46e5, #6366f1);
      border: 1px solid rgba(255,255,255,0.15);
      color: #ffffff;
      border-radius: 14px;
      font-size: 1.02rem;
      font-weight: 800;
      cursor: pointer;
      display: flex;
      align-items: center;
      justify-content: center;
      gap: 8px;
      box-shadow: 0 6px 20px rgba(99, 102, 241, 0.35);
      transition: all 0.15s ease;
    }
    .btn-hold:hover { filter: brightness(1.1); }
    .btn-hold:active { transform: scale(0.97); }

    /* QUICK PILLS */
    .pills-grid {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 8px;
    }
    .pill {
      background: rgba(255,255,255,0.04);
      border: 1px solid var(--card-border);
      color: var(--text);
      padding: 10px 6px;
      border-radius: 10px;
      font-size: 0.82rem;
      font-weight: 700;
      cursor: pointer;
      text-align: center;
      display: flex;
      flex-direction: column;
      gap: 2px;
      transition: all 0.12s ease;
    }
    .pill span {
      font-size: 0.68rem;
      color: var(--muted);
      font-weight: 500;
    }
    .pill:hover {
      background: rgba(255,255,255,0.09);
      border-color: var(--cyan);
    }
    .pill:active { transform: scale(0.95); }
    .pill.active {
      background: rgba(6, 182, 212, 0.2);
      border-color: var(--cyan);
      color: var(--cyan);
    }
    .btn-jog {
      flex: 1;
      padding: 9px 3px;
      background: rgba(255,255,255,0.05);
      border: 1px solid var(--card-border);
      color: var(--text);
      border-radius: 8px;
      font-size: 0.80rem;
      font-weight: 700;
      cursor: pointer;
      text-align: center;
      transition: all 0.1s ease;
    }
    .btn-jog:hover { background: rgba(255,255,255,0.12); border-color: var(--amber); }
    .btn-jog:active { transform: scale(0.93); }
    .btn-jog-home {
      background: rgba(245, 158, 11, 0.2);
      border-color: var(--amber);
      color: var(--amber);
      font-weight: 800;
      flex: 1.4;
    }

    /* SLIDERS */
    .control-group {
      margin-top: 10px;
      display: flex;
      flex-direction: column;
      gap: 6px;
    }
    .slider-header {
      display: flex;
      justify-content: space-between;
      font-size: 0.82rem;
      font-weight: 700;
    }
    input[type=range] {
      width: 100%;
      accent-color: var(--cyan);
      height: 6px;
      border-radius: 3px;
      background: rgba(255,255,255,0.1);
      outline: none;
      cursor: pointer;
    }
    .slider-labels {
      display: flex;
      justify-content: space-between;
      font-size: 0.70rem;
      color: var(--muted);
    }

    /* STATUS BAR */
    .status-bar {
      font-size: 0.8rem;
      color: var(--muted);
      text-align: center;
      padding: 8px;
      background: rgba(0,0,0,0.3);
      border-radius: 10px;
      border: 1px solid var(--card-border);
      min-height: 34px;
      display: flex;
      align-items: center;
      justify-content: center;
    }
  </style>
</head>
<body>
  <div class="container">
    <header>
      <div class="badge-strip">
        <span class="badge" style="color: var(--cyan); border-color: var(--cyan);">2D Closed-Form IK</span>
        <span class="badge" style="color: var(--emerald); border-color: var(--emerald);">Knee S2 (Ch 1)</span>
        <span class="badge" style="color: var(--amber); border-color: var(--amber);">Hand S4 (Ch 3)</span>
        <span class="badge" style="color: var(--muted);">Servos 1 &amp; 3 Disabled</span>
        <span class="badge" id="i2c-badge" style="color: var(--emerald); border-color: var(--emerald);">&bull; PCA9685 OK</span>
      </div>
      <div class="title">Biped Leg &amp; Arm Studio</div>
      <div class="subtitle">Knee IK (Ch 1) | Hand Servo 4 (Ch 3)</div>
    </header>

    <!-- 1. LIVE HERO DISPLAY -->
    <div class="card hero-display">
      <div class="hero-stat">
        <div class="stat-label">Height (Z)</div>
        <div class="stat-val" id="disp-z">100.0</div>
        <div class="stat-unit">millimeters</div>
      </div>
      <div class="hero-stat">
        <div class="stat-label">Stride (X)</div>
        <div class="stat-val x-val" id="disp-x">0.0</div>
        <div class="stat-unit">millimeters</div>
      </div>
    </div>

    <!-- 2. PRIMARY MOTION & DEDICATED HOLD BUTTON -->
    <div class="card" style="border-top: 3px solid var(--indigo);">
      <div class="section-title">
        <span>âš¡ Direct Motion &amp; Hold</span>
        <span style="font-size: 0.68rem; color: var(--muted); text-transform: none;">Zero Secondary Settle</span>
      </div>
      <div class="motion-grid">
        <button class="btn-motion btn-fwd" onclick="triggerForwardDirect()">
          â–¶ FORWARD<br>
          <span class="step-sub">Move to 71Â°</span>
        </button>
        <button class="btn-motion btn-back" onclick="triggerBackwardDirect()">
          â—€ BACKWARD<br>
          <span class="step-sub">Move to 84Â°</span>
        </button>
      </div>

      <!-- DEDICATED HOLD POSITION BUTTON -->
      <button class="btn-hold" onclick="triggerHoldPosition()">
        ðŸ”’ HOLD POSITION (Neutral 75Â° / 100mm)
      </button>
    </div>

    <!-- 3. QUICK CARTESIAN PRESET PILLS -->
    <div class="card">
      <div class="section-title">
        <span>Cartesian Presets</span>
        <span style="font-size: 0.68rem; color: var(--muted); text-transform: none;">Millimeters</span>
      </div>
      <div class="pills-grid">
        <button class="pill active" onclick="setIKPreset(0, 100)">
          Neutral<span>Z: 100mm, X: 0</span>
        </button>
        <button class="pill" onclick="setIKPreset(0, 98)">
          Crouch<span>Z: 98mm, X: 0</span>
        </button>
        <button class="pill" onclick="setIKPreset(0, 96.7)">
          Back Peak<span>Z: 96.7mm (84Â°)</span>
        </button>
        <button class="pill" onclick="setIKPreset(8, 101.2)">
          Fwd Peak<span>Z: 101.2mm (71Â°)</span>
        </button>
        <button class="pill" onclick="setIKPreset(-8, 96.7)">
          Back Stride<span>Z: 96.7mm, X: -8</span>
        </button>
        <button class="pill" onclick="setIKPreset(0, 101.2)">
          Extend<span>Z: 101mm, X: 0</span>
        </button>
      </div>
    </div>

    <!-- 4. CARTESIAN SLIDERS -->
    <div class="card">
      <div class="section-title">
        <span>âœŽ Cartesian Adjustments</span>
        <span style="font-size: 0.68rem; color: var(--muted); text-transform: none;">Real-Time Kinematics</span>
      </div>

      <!-- Z Height Slider -->
      <div class="control-group">
        <div class="slider-header">
          <span>Vertical Height (Z)</span>
          <span id="label-z" style="color: var(--cyan);">100.0 mm</span>
        </div>
        <input type="range" id="slider-z" min="95.0" max="102.5" step="0.5" value="100.0" oninput="onZChange(this.value)">
        <div class="slider-labels">
          <span>95mm (Crouch)</span>
          <span>100mm (Nominal)</span>
          <span>102.5mm (Extension)</span>
        </div>
      </div>

      <!-- X Stride Slider -->
      <div class="control-group" style="margin-top: 14px;">
        <div class="slider-header">
          <span>Horizontal Stride (X)</span>
          <span id="label-x" style="color: #38bdf8;">0.0 mm</span>
        </div>
        <input type="range" id="slider-x" min="-12.0" max="12.0" step="0.5" value="0.0" oninput="onXChange(this.value)">
        <div class="slider-labels">
          <span>-12mm (Backward)</span>
          <span>0mm (Center)</span>
          <span>+12mm (Forward)</span>
        </div>
      </div>
    </div>

    <!-- 5. OTHER HAND SERVO 4 (CH 3) -->
    <div class="card" style="border-top: 3px solid var(--amber);">
      <div class="section-title">
        <span>Hand Servo 4 (PCA9685 Ch 3)</span>
        <span id="label-s4-deg" style="font-size: 0.95rem; color: var(--amber); font-weight: 800;">75&deg;</span>
      </div>

      <!-- Live Angle Slider -->
      <div class="control-group" style="margin-top: 8px;">
        <div class="slider-header">
          <span>Servo 4 Angle</span>
          <span id="label-s4-slider" style="color: var(--amber);">75&deg;</span>
        </div>
        <input type="range" id="slider-s4" min="0" max="180" step="1" value="75" oninput="onS4Slider(this.value)">
        <div class="slider-labels">
          <span>0&deg; (Min)</span>
          <span>75&deg; (Home)</span>
          <span>180&deg; (Max)</span>
        </div>
      </div>

      <!-- Fine Step Jog Buttons: Easily test small increments -->
      <div style="font-size: 0.70rem; color: var(--muted); font-weight: 700; text-transform: uppercase; margin-top: 12px; margin-bottom: 5px;">
        Step Jog (Observe Hand Swing):
      </div>
      <div style="display: flex; gap: 5px;">
        <button class="btn-jog" onclick="jogS4(-10)">-10&deg;</button>
        <button class="btn-jog" onclick="jogS4(-2)">-2&deg;</button>
        <button class="btn-jog" onclick="jogS4(-1)">-1&deg;</button>
        <button class="btn-jog btn-jog-home" onclick="sendS4(75)">75&deg; Home</button>
        <button class="btn-jog" onclick="jogS4(+1)">+1&deg;</button>
        <button class="btn-jog" onclick="jogS4(+2)">+2&deg;</button>
        <button class="btn-jog" onclick="jogS4(+10)">+10&deg;</button>
      </div>

      <!-- Direction Discovery Quick Tests -->
      <div style="font-size: 0.70rem; color: var(--muted); font-weight: 700; text-transform: uppercase; margin-top: 14px; margin-bottom: 5px;">
        Direction Probe (Which is Fwd / Back?):
      </div>
      <div class="motion-grid">
        <button class="btn-motion" style="background: linear-gradient(135deg, #0284c7, #38bdf8); padding: 12px 8px;" onclick="sendS4(65)">
          TEST 65&deg; (-10&deg;)
          <span class="step-sub">Move Lower</span>
        </button>
        <button class="btn-motion" style="background: linear-gradient(135deg, #7c3aed, #a855f7); padding: 12px 8px;" onclick="sendS4(85)">
          TEST 85&deg; (+10&deg;)
          <span class="step-sub">Move Higher</span>
        </button>
      </div>

      <!-- Active Forward & Backward Smooth Motion Buttons for Servo 4 -->
      <div class="motion-grid" style="margin-top: 14px;">
        <button class="btn-motion btn-fwd" style="padding: 14px 8px;" onclick="triggerS4Forward()">
          &#9654; S4 FORWARD
          <span class="step-sub" id="label-s4-fwd-target">Smooth Move to 85&deg;</span>
        </button>
        <button class="btn-motion btn-back" style="padding: 14px 8px;" onclick="triggerS4Backward()">
          &#9664; S4 BACKWARD
          <span class="step-sub" id="label-s4-back-target">Smooth Move to 71&deg;</span>
        </button>
      </div>

      <!-- DEDICATED SERVO 4 HOME POSITION BUTTON -->
      <button class="btn-hold" style="background: linear-gradient(135deg, #d97706, #f59e0b); margin-top: 10px;" onclick="triggerS4Home()">
        &#128274; S4 HOME POSITION (75&deg; Neutral)
      </button>

      <!-- Direction Calibration Assignment -->
      <div style="font-size: 0.70rem; color: var(--muted); font-weight: 700; text-transform: uppercase; margin-top: 14px; margin-bottom: 5px;">
        Direction Config:
      </div>
      <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 8px;">
        <button class="pill active" id="pill-cfg-85fwd" onclick="setS4Config(85, 71)" style="padding: 8px 4px;">
          85&deg; Fwd / 71&deg; Back
          <span>(Active) Higher = Forward</span>
        </button>
        <button class="pill" id="pill-cfg-71fwd" onclick="setS4Config(71, 85)" style="padding: 8px 4px;">
          71&deg; Fwd / 85&deg; Back
          <span>Lower = Forward</span>
        </button>
      </div>

      <!-- Quick Angle Presets -->
      <div style="font-size: 0.70rem; color: var(--muted); font-weight: 700; text-transform: uppercase; margin-top: 12px; margin-bottom: 5px;">
        Angle Presets:
      </div>
      <div class="pills-grid" style="grid-template-columns: repeat(4, 1fr); gap: 6px;">
        <button class="pill" id="pill-s4-0" onclick="sendS4(0)">0&deg;<span>Min</span></button>
        <button class="pill" id="pill-s4-71" onclick="sendS4(71)">71&deg;<span>Back</span></button>
        <button class="pill active" id="pill-s4-75" onclick="sendS4(75)">75&deg;<span>Home</span></button>
        <button class="pill" id="pill-s4-85" onclick="sendS4(85)">85&deg;<span>Fwd</span></button>
        <button class="pill" id="pill-s4-90" onclick="sendS4(90)">90&deg;<span>Mid</span></button>
        <button class="pill" id="pill-s4-135" onclick="sendS4(135)">135&deg;</button>
        <button class="pill" id="pill-s4-180" onclick="sendS4(180)">180&deg;<span>Max</span></button>
        <button class="pill" onclick="runS4DirectionTest()">Auto<span>Test</span></button>
      </div>
    </div>

    <!-- STATUS BAR -->
    <div class="status-bar" id="statusBar">Ready. Click Hold Position to lock at 75&deg;.</div>
  </div>

  <script>
    let currentX = 0.0;
    let currentZ = 100.0;

    function updateIKDisplay(x, z, statusMsg) {
      currentX = parseFloat(x);
      currentZ = parseFloat(z);
      document.getElementById('disp-z').innerText = currentZ.toFixed(1);
      document.getElementById('disp-x').innerText = (currentX >= 0 ? '+' : '') + currentX.toFixed(1);
      document.getElementById('slider-z').value = currentZ;
      document.getElementById('slider-x').value = currentX;
      document.getElementById('label-z').innerText = currentZ.toFixed(1) + ' mm';
      document.getElementById('label-x').innerText = (currentX >= 0 ? '+' : '') + currentX.toFixed(1) + ' mm';
      if (statusMsg) document.getElementById('statusBar').innerText = statusMsg;

      // Update active pill
      document.querySelectorAll('.pill').forEach(btn => {
        let txt = btn.querySelector('span').innerText;
        if (txt.includes('Z: ' + Math.round(currentZ))) {
          btn.classList.add('active');
        } else {
          btn.classList.remove('active');
        }
      });
    }

    function sendIK(x, z, msg) {
      updateIKDisplay(x, z, msg || ('Moving to Z=' + z.toFixed(1) + 'mm, X=' + x.toFixed(1) + 'mm...'));
      fetch('/set_ik?x_mm=' + x + '&z_mm=' + z)
        .then(r => r.json())
        .then(d => {
          updateIKDisplay(d.x_mm, d.z_mm, 'Position Reached: Z=' + d.z_mm + 'mm, X=' + d.x_mm + 'mm');
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'IK Error: ' + err;
        });
    }

    function setIKPreset(x, z) {
      sendIK(x, z);
    }

    function onZChange(val) {
      let z = parseFloat(val);
      sendIK(currentX, z, 'Adjusting Height: ' + z.toFixed(1) + 'mm');
    }

    function onXChange(val) {
      let x = parseFloat(val);
      sendIK(x, currentZ, 'Adjusting Stride: ' + x.toFixed(1) + 'mm');
    }

    function triggerForwardDirect() {
      document.getElementById('statusBar').innerText = 'Moving Forward to 71Â°...';
      fetch('/forward')
        .then(r => r.json())
        .then(d => {
          setTimeout(() => {
            fetch('/status').then(r => r.json()).then(st => {
              updateIKDisplay(st.x_mm || 8.0, st.z_mm || 101.2, 'Forward Reached: Holding 71Â°');
            });
          }, 550);
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'Forward Error: ' + err;
        });
    }

    function triggerBackwardDirect() {
      document.getElementById('statusBar').innerText = 'Moving Backward to 84Â°...';
      fetch('/backward')
        .then(r => r.json())
        .then(d => {
          setTimeout(() => {
            fetch('/status').then(r => r.json()).then(st => {
              updateIKDisplay(st.x_mm || -8.0, st.z_mm || 96.7, 'Backward Reached: Holding 84Â°');
            });
          }, 550);
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'Backward Error: ' + err;
        });
    }

    function triggerHoldPosition() {
      document.getElementById('statusBar').innerText = 'Moving to Hold Position (75° Neutral)...';
      fetch('/hold')
        .then(r => r.json())
        .then(d => {
          setTimeout(() => {
            fetch('/status').then(r => r.json()).then(st => {
              updateIKDisplay(0.0, 100.0, 'Locked at Hold Position: Neutral 75° (Z = 100.0mm)');
            });
          }, 450);
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'Hold Error: ' + err;
        });
    }

    let currentS4 = 75;
    let s4Fwd = 85;
    let s4Back = 71;

    function updateS4Display(deg, msg) {
      let val = Math.round(parseFloat(deg));
      currentS4 = val;
      document.getElementById('label-s4-deg').innerText = val + '°';
      document.getElementById('label-s4-slider').innerText = val + '°';
      document.getElementById('slider-s4').value = val;
      if (msg) document.getElementById('statusBar').innerText = msg;

      [0, 71, 75, 85, 90, 135, 180].forEach(p => {
        let el = document.getElementById('pill-s4-' + p);
        if (el) {
          if (p === val) el.classList.add('active');
          else el.classList.remove('active');
        }
      });
    }

    function sendS4(deg) {
      updateS4Display(deg, 'Setting Hand Servo 4 to ' + deg + '°...');
      fetch('/set_s4?val=' + deg)
        .then(r => r.json())
        .then(d => {
          updateS4Display(d.s4, 'Hand Servo 4 locked at ' + d.s4 + '°');
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'Servo 4 Error: ' + err;
        });
    }

    function onS4Slider(val) {
      sendS4(val);
    }

    function jogS4(delta) {
      let target = Math.round(currentS4 + delta);
      target = Math.max(0, Math.min(180, target));
      sendS4(target);
    }

    function runS4DirectionTest() {
      let home = 75;
      document.getElementById('statusBar').innerText = 'Step 1/4: Moving to 71° (-4°). Watch hand direction!';
      sendS4(71);
      setTimeout(() => {
        document.getElementById('statusBar').innerText = 'Step 2/4: Returning to 75° Home...';
        sendS4(home);
        setTimeout(() => {
          document.getElementById('statusBar').innerText = 'Step 3/4: Moving to 85° (+10°). Watch hand direction!';
          sendS4(85);
          setTimeout(() => {
            document.getElementById('statusBar').innerText = 'Step 4/4: Returned to 75° Home. Which angle swung Forward?';
            sendS4(home);
          }, 1400);
        }, 1200);
      }, 1400);
    }

    function setS4Config(fwd, back) {
      s4Fwd = fwd;
      s4Back = back;
      let elFwd = document.getElementById('label-s4-fwd-target');
      let elBack = document.getElementById('label-s4-back-target');
      if (elFwd) elFwd.innerText = 'Target: ' + fwd + '°';
      if (elBack) elBack.innerText = 'Target: ' + back + '°';
      document.getElementById('statusBar').innerText = 'Configured: Servo 4 Forward=' + fwd + '°, Backward=' + back + '°';
      fetch('/set_s4_config?fwd=' + fwd + '&back=' + back);
      let p65 = document.getElementById('pill-cfg-65fwd');
      let p85 = document.getElementById('pill-cfg-85fwd');
      if (p65 && p85) {
        if (fwd === 65) {
          p65.classList.add('active');
          p85.classList.remove('active');
        } else {
          p85.classList.add('active');
          p65.classList.remove('active');
        }
      }
    }

    function triggerS4Forward() {
      document.getElementById('statusBar').innerText = 'Servo 4 Moving Forward to ' + s4Fwd + '°...';
      fetch('/s4_forward')
        .then(r => r.json())
        .then(d => {
          updateS4Display(d.s4, 'Servo 4 at Forward Peak (' + d.s4 + '°)');
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'S4 Forward Error: ' + err;
        });
    }

    function triggerS4Backward() {
      document.getElementById('statusBar').innerText = 'Servo 4 Moving Backward to ' + s4Back + '°...';
      fetch('/s4_backward')
        .then(r => r.json())
        .then(d => {
          updateS4Display(d.s4, 'Servo 4 at Backward Peak (' + d.s4 + '°)');
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'S4 Backward Error: ' + err;
        });
    }

    function triggerS4Home() {
      document.getElementById('statusBar').innerText = 'Moving Servo 4 to Home (75° Neutral)...';
      fetch('/s4_home')
        .then(r => r.json())
        .then(d => {
          setTimeout(() => {
            updateS4Display(75, '🔒 Servo 4 Locked at Home Position (75°)');
          }, 600);
        })
        .catch(err => {
          document.getElementById('statusBar').innerText = 'S4 Home Error: ' + err;
        });
    }

    function init() {
      fetch('/status').then(r => r.json()).then(d => {
        updateIKDisplay(d.x_mm || 0.0, d.z_mm || 100.0, 'Ready. Use Forward/Backward or Hold Position.');
        if (d.s4 !== undefined) {
          updateS4Display(d.s4);
        }
        if (d.s4_fwd !== undefined && d.s4_back !== undefined) {
          s4Fwd = Math.round(d.s4_fwd);
          s4Back = Math.round(d.s4_back);
          let elFwd = document.getElementById('label-s4-fwd-target');
          let elBack = document.getElementById('label-s4-back-target');
          if (elFwd) elFwd.innerText = 'Target: ' + s4Fwd + '°';
          if (elBack) elBack.innerText = 'Target: ' + s4Back + '°';
          let p65 = document.getElementById('pill-cfg-65fwd');
          let p85 = document.getElementById('pill-cfg-85fwd');
          if (p65 && p85) {
            if (s4Fwd === 65) {
              p65.classList.add('active');
            } else if (s4Fwd === 85) {
              p85.classList.add('active');
            }
          }
        }
        let badge = document.getElementById('i2c-badge');
        if (badge) {
          if (d.i2cOk) {
            badge.innerText = '• PCA9685 OK';
            badge.style.color = 'var(--emerald)';
            badge.style.borderColor = 'var(--emerald)';
          } else {
            badge.innerText = 'PCA9685 OFFLINE';
            badge.style.color = 'var(--rose)';
            badge.style.borderColor = 'var(--rose)';
          }
        }
      }).catch(err => {
        document.getElementById('statusBar').innerText = 'Connection error: ' + err;
      });
    }
    window.onload = init;
  </script>
</body>
</html>
)rawliteral";


// =============================================================================
// 4. HTTP Route Handlers
// =============================================================================
void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "-1");
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleSetConfig() {
  activeMode = MODE_IDLE;
  if (server.hasArg("min")) s2MinLimit = server.arg("min").toFloat();
  if (server.hasArg("max")) s2MaxLimit = server.arg("max").toFloat();
  if (server.hasArg("back")) s2BackwardTarget = server.arg("back").toFloat();
  if (server.hasArg("fwd")) s2ForwardTarget = server.arg("fwd").toFloat();
  if (server.hasArg("dur")) {
    int d = server.arg("dur").toInt();
    if (d >= 200 && d <= 15000) strokeDurationMs = d;
  }

  // Safety checks & clamping
  s2MinLimit = constrain(s2MinLimit, 0.0f, 175.0f);
  if (s2MaxLimit < s2ForwardTarget) s2MaxLimit = s2ForwardTarget + 5.0f;
  s2MaxLimit = constrain(s2MaxLimit, s2MinLimit + 1.0f, 180.0f);
  s2BackwardTarget = constrain(s2BackwardTarget, s2MinLimit, s2MaxLimit);
  s2ForwardTarget = constrain(s2ForwardTarget, s2MinLimit, s2MaxLimit);

  // Persist to flash
  prefs.putFloat("s2_min", s2MinLimit);
  prefs.putFloat("s2_max", s2MaxLimit);
  prefs.putFloat("s2_back", s2BackwardTarget);
  prefs.putFloat("s2_fwd", s2ForwardTarget);
  prefs.putULong("s2_dur", strokeDurationMs);

  // Physically move servo to backward target to confirm
  setServo2WithDither(s2BackwardTarget);

  String json = "{";
  json += "\"status\":\"ok\",";
  json += "\"min\":" + String(s2MinLimit, 1) + ",";
  json += "\"max\":" + String(s2MaxLimit, 1) + ",";
  json += "\"back\":" + String(s2BackwardTarget, 1) + ",";
  json += "\"fwd\":" + String(s2ForwardTarget, 1) + ",";
  json += "\"dur\":" + String(strokeDurationMs) + ",";
  json += "\"s2\":" + String(currentAngle2);
  json += "}";
  server.send(200, "application/json", json);
}

void handleSetIK() {
  activeMode = MODE_IDLE;
  lockServosAtHome();
  float x = current_x_cm;
  float z = current_z_cm;
  if (server.hasArg("x")) x = server.arg("x").toFloat();
  if (server.hasArg("z")) z = server.arg("z").toFloat();
  if (server.hasArg("x_mm")) x = server.arg("x_mm").toFloat() / 10.0f;
  if (server.hasArg("z_mm")) z = server.arg("z_mm").toFloat() / 10.0f;
  
  setServo2IK(x, z);
  String json = "{\"status\":\"ok\",\"x_mm\":" + String(current_x_cm * 10.0f, 1) + 
                ",\"z_mm\":" + String(current_z_cm * 10.0f, 1) + 
                ",\"s2\":" + String(currentAngle2) + "}";
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

void handleResetHomeIK() {
  setServo2IK(0.0f, NOMINAL_STANCE_Z_CM);
  String json = "{\"status\":\"ok\",\"x_mm\":0.0,\"z_mm\":100.0,\"s2\":" + String(currentAngle2) + "}";
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

void handleSetS2() {
  activeMode = MODE_IDLE;
  if (server.hasArg("val")) {
    float val = server.arg("val").toFloat();
    setServo2WithDither(val);
    server.send(200, "application/json", "{\"status\":\"ok\",\"s2\":" + String(currentAngle2) + "}");
  } else {
    server.send(400, "application/json", "{\"error\":\"Missing val\"}");
  }
}

void handleSetS4() {
  if (server.hasArg("val")) {
    float val = server.arg("val").toFloat();
    unsigned long dur = s4DurationMs;
    if (server.hasArg("dur")) dur = server.arg("dur").toInt();
    if (server.hasArg("speed")) dur = server.arg("speed").toInt();
    if (server.hasArg("fast") && server.arg("fast").toInt() == 1) {
      s4Moving = false;
      setServo4(val);
    } else {
      smoothMoveServo4(val, dur);
    }
    server.send(200, "application/json", "{\"status\":\"ok\",\"s4\":" + String((int)round(val)) + ",\"dur\":" + String(dur) + "}");
  } else {
    server.send(400, "application/json", "{\"error\":\"Missing val\"}");
  }
}

void handleS4Forward() {
  smoothMoveServo4(s4ForwardPeak, s4DurationMs);
  server.send(200, "application/json", "{\"status\":\"ok\",\"s4\":" + String((int)round(s4ForwardPeak)) + ",\"mode\":\"s4_forward\",\"target\":" + String(s4ForwardPeak, 1) + ",\"dur\":" + String(s4DurationMs) + "}");
}

void handleS4Backward() {
  smoothMoveServo4(s4BackwardPeak, s4DurationMs);
  server.send(200, "application/json", "{\"status\":\"ok\",\"s4\":" + String((int)round(s4BackwardPeak)) + ",\"mode\":\"s4_backward\",\"target\":" + String(s4BackwardPeak, 1) + ",\"dur\":" + String(s4DurationMs) + "}");
}

void handleS4Home() {
  smoothMoveServo4((float)homeAngle4, s4DurationMs);
  server.send(200, "application/json", "{\"status\":\"ok\",\"s4\":" + String(homeAngle4) + ",\"mode\":\"s4_home\",\"target\":" + String(homeAngle4) + ",\"dur\":" + String(s4DurationMs) + "}");
}

void handleSetS4Config() {
  if (server.hasArg("fwd")) {
    s4ForwardPeak = server.arg("fwd").toFloat();
    prefs.putFloat("s4_fwd", s4ForwardPeak);
  }
  if (server.hasArg("back")) {
    s4BackwardPeak = server.arg("back").toFloat();
    prefs.putFloat("s4_back", s4BackwardPeak);
  }
  if (server.hasArg("dur")) {
    int d = server.arg("dur").toInt();
    if (d >= 200 && d <= 10000) {
      s4DurationMs = d;
      prefs.putULong("s4_dur", s4DurationMs);
    }
  }
  server.send(200, "application/json", "{\"status\":\"ok\",\"s4_fwd\":" + String(s4ForwardPeak, 1) + ",\"s4_back\":" + String(s4BackwardPeak, 1) + ",\"s4_dur\":" + String(s4DurationMs) + "}");
}

// Convenient Direct URL endpoints: /go?val=90 or /angle?val=85
void handleGo() {
  activeMode = MODE_IDLE;
  float target = currentAngleFloat2;
  if (server.hasArg("val")) target = server.arg("val").toFloat();
  else if (server.hasArg("angle")) target = server.arg("angle").toFloat();
  else if (server.hasArg("deg")) target = server.arg("deg").toFloat();
  
  target = constrain(target, s2MinLimit, s2MaxLimit);
  setServo2WithDither(target);
  server.send(200, "application/json", "{\"status\":\"ok\",\"s2\":" + String(currentAngle2) + "}");
}

// Automated Test Sweep for MG995: 0 -> 45 -> 90 -> 135 -> 180 -> 90 -> 0
void handleTestSweep() {
  activeMode = MODE_IDLE;
  lockServosAtHome();
  seqPoints[0] = 0.0f;
  seqPoints[1] = 45.0f;
  seqPoints[2] = 90.0f;
  seqPoints[3] = 135.0f;
  seqPoints[4] = 180.0f;
  seqPoints[5] = 90.0f;
  seqPoints[6] = 0.0f;
  seqCount = 7;
  seqIndex = 0;
  seqLoop = false;
  wpDurationMs = 700;
  wpStartAngle = currentAngleFloat2;
  wpTargetAngle = seqPoints[0];
  strokeStartTime = millis();
  activeMode = MODE_PLAY_SEQUENCE;
  server.send(200, "application/json", "{\"status\":\"ok\",\"test_sweep\":\"started\",\"waypoints\":7}");
}

void handleSetServo() {
  activeMode = MODE_IDLE;
  if (server.hasArg("s") && server.hasArg("val")) {
    int s = server.arg("s").toInt();
    float val = server.arg("val").toFloat();
    if (s == 2) {
      setServo2WithDither(val);
    } else if (s == 4) {
      setServo4(val);
    }
    server.send(200, "application/json", "{\"status\":\"ok\",\"s\":" + String(s) + ",\"val\":" + String(val) + "}");
  } else {
    server.send(400, "application/json", "{\"error\":\"Missing parameters\"}");
  }
}

void handleKneeOnce() {
  activeMode = MODE_IDLE;
  lockServosAtHome();
  
  if (server.hasArg("speed")) {
    int spd = server.arg("speed").toInt();
    if (spd >= 200 && spd <= 15000) strokeDurationMs = spd;
  }
  
  setServo2(s2BackwardTarget);
  motionPhase = 0;
  strokeStartTime = millis();
  activeMode = MODE_KNEE_ONCE;
  
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"knee_once\",\"duration\":" + String(strokeDurationMs) + "}");
}

void handleForward() {
  activeMode = MODE_IDLE;
  lockServosAtHome();
  unsigned long dur = 500;
  if (server.hasArg("speed")) {
    int spd = server.arg("speed").toInt();
    if (spd >= 100 && spd <= 15000) dur = spd;
  }
  strokeDurationMs = dur;
  startAngleMove = currentAngleFloat2;
  targetAngleMove = s2ForwardPeak; // Direct to 71.0 deg (No secondary hold position)
  strokeStartTime = millis();
  activeMode = MODE_MOVE_TO_TARGET;
  current_x_cm = 0.8f;
  current_z_cm = 10.12f;
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"forward\",\"target\":" + String(s2ForwardPeak, 1) + ",\"duration\":" + String(strokeDurationMs) + ",\"s2\":" + String(currentAngle2) + "}");
}

void handleBackward() {
  activeMode = MODE_IDLE;
  lockServosAtHome();
  unsigned long dur = 500;
  if (server.hasArg("speed")) {
    int spd = server.arg("speed").toInt();
    if (spd >= 100 && spd <= 15000) dur = spd;
  }
  strokeDurationMs = dur;
  startAngleMove = currentAngleFloat2;
  targetAngleMove = s2BackwardPeak; // Direct to 84.0 deg (No secondary hold position)
  strokeStartTime = millis();
  activeMode = MODE_MOVE_TO_TARGET;
  current_x_cm = -0.8f;
  current_z_cm = 9.67f;
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"backward\",\"target\":" + String(s2BackwardPeak, 1) + ",\"duration\":" + String(strokeDurationMs) + ",\"s2\":" + String(currentAngle2) + "}");
}

void handleHold() {
  activeMode = MODE_IDLE;
  lockServosAtHome();
  unsigned long dur = 400;
  if (server.hasArg("speed")) {
    int spd = server.arg("speed").toInt();
    if (spd >= 100 && spd <= 15000) dur = spd;
  }
  strokeDurationMs = dur;
  startAngleMove = currentAngleFloat2;
  targetAngleMove = (float)homeAngle2; // 75.0 deg (Neutral Stance)
  strokeStartTime = millis();
  activeMode = MODE_MOVE_TO_TARGET;
  current_x_cm = 0.0f;
  current_z_cm = NOMINAL_STANCE_Z_CM;
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"hold_position\",\"target\":" + String(homeAngle2) + ",\"duration\":" + String(strokeDurationMs) + ",\"s2\":" + String(currentAngle2) + "}");
}

void handleAutoS2() {
  if (server.hasArg("run") && server.arg("run").toInt() == 0) {
    activeMode = MODE_IDLE;
    setServo2(currentAngleFloat2);
  } else {
    lockServosAtHome();
    if (server.hasArg("speed")) {
      int spd = server.arg("speed").toInt();
      if (spd >= 200 && spd <= 15000) strokeDurationMs = spd;
    }
    setServo2(s2BackwardTarget);
    motionPhase = 0;
    strokeStartTime = millis();
    activeMode = MODE_KNEE_AUTO;
  }
  server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":" + String(activeMode) + "}");
}

void handlePlaySeq() {
  activeMode = MODE_IDLE;
  lockServosAtHome();

  if (server.hasArg("pts")) {
    String ptsStr = server.arg("pts");
    seqCount = 0;
    int startIdx = 0;
    while (startIdx < ptsStr.length() && seqCount < MAX_WAYPOINTS) {
      int commaIdx = ptsStr.indexOf(',', startIdx);
      String token;
      if (commaIdx == -1) {
        token = ptsStr.substring(startIdx);
        startIdx = ptsStr.length();
      } else {
        token = ptsStr.substring(startIdx, commaIdx);
        startIdx = commaIdx + 1;
      }
      token.trim();
      if (token.length() > 0) {
        seqPoints[seqCount++] = token.toFloat();
      }
    }
  }

  if (server.hasArg("speed")) {
    int spd = server.arg("speed").toInt();
    if (spd >= 200 && spd <= 15000) wpDurationMs = spd;
  }

  seqLoop = (server.hasArg("loop") && server.arg("loop").toInt() == 1);

  if (seqCount >= 1) {
    wpStartAngle = currentAngleFloat2;
    wpTargetAngle = seqPoints[0];
    seqIndex = 0;
    strokeStartTime = millis();
    activeMode = MODE_PLAY_SEQUENCE;
    server.sendHeader("Cache-Control", "no-cache");
    server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"play_seq\",\"count\":" + String(seqCount) + "}");
  } else {
    server.send(400, "application/json", "{\"error\":\"No points provided\"}");
  }
}

void handleStop() {
  activeMode = MODE_IDLE;
  setServo2(currentAngleFloat2);
  lockServosAtHome();
  server.send(200, "application/json", "{\"status\":\"ok\",\"mode\":\"idle\",\"s2\":" + String(currentAngle2) + "}");
}

void handleResetHome() {
  applyHome();
  String json = "{\"status\":\"ok\",\"s1\":" + String(homeAngle1) + ",\"s2\":" + String(homeAngle2) + ",\"s3\":" + String(homeAngle3) + ",\"s4\":" + String(homeAngle4) + "}";
  server.send(200, "application/json", json);
}

void handleSaveHome() {
  if (server.hasArg("s2")) {
    homeAngle2 = server.arg("s2").toInt();
    prefs.putInt("home2", homeAngle2);
  }
  if (server.hasArg("s4")) {
    homeAngle4 = server.arg("s4").toInt();
    prefs.putInt("home4", homeAngle4);
  }
  String json = "{\"status\":\"saved\",\"s1\":" + String(homeAngle1) + ",\"s2\":" + String(homeAngle2) + ",\"s3\":" + String(homeAngle3) + ",\"s4\":" + String(homeAngle4) + "}";
  server.send(200, "application/json", json);
}

void handleStatus() {
  Wire.beginTransmission(PCA9685_I2C_ADDR);
  byte i2cErr = Wire.endTransmission();

  String json = "{";
  json += "\"s1\":" + String(currentAngle1) + ",";
  json += "\"s2\":" + String(currentAngle2) + ",";
  json += "\"s3\":" + String(currentAngle3) + ",";
  json += "\"s4\":" + String(currentAngle4) + ",";
  json += "\"s4_fwd\":" + String(s4ForwardPeak, 1) + ",";
  json += "\"s4_back\":" + String(s4BackwardPeak, 1) + ",";
  json += "\"s4_dur\":" + String(s4DurationMs) + ",";
  json += "\"home1\":" + String(homeAngle1) + ",";
  json += "\"home2\":" + String(homeAngle2) + ",";
  json += "\"home3\":" + String(homeAngle3) + ",";
  json += "\"home4\":" + String(homeAngle4) + ",";
  json += "\"min\":" + String(s2MinLimit, 1) + ",";
  json += "\"max\":" + String(s2MaxLimit, 1) + ",";
  json += "\"back\":" + String(s2BackwardTarget, 1) + ",";
  json += "\"fwd\":" + String(s2ForwardTarget, 1) + ",";
  json += "\"dur\":" + String(strokeDurationMs) + ",";
  json += "\"activeMode\":" + String(activeMode) + ",";
  json += "\"i2cOk\":" + String(i2cErr == 0 ? "true" : "false") + ",";
  json += "\"i2cCode\":" + String(i2cErr) + ",";
  json += "\"ip\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString()) + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleDiag() {
  Wire.beginTransmission(0x40);
  byte err = Wire.endTransmission();

  uint8_t mode1 = 0;
  uint16_t ch1_off = 0;
  if (err == 0) {
    Wire.beginTransmission(0x40);
    Wire.write(0x00); // MODE1
    Wire.endTransmission();
    Wire.requestFrom((uint8_t)0x40, (uint8_t)1);
    if (Wire.available()) mode1 = Wire.read();

    Wire.beginTransmission(0x40);
    Wire.write(0x0C); // LED1_OFF_L (Channel 1: Servo 2)
    Wire.endTransmission();
    Wire.requestFrom((uint8_t)0x40, (uint8_t)2);
    if (Wire.available() >= 2) {
      uint8_t l = Wire.read();
      uint8_t h = Wire.read();
      ch1_off = (uint16_t)l | ((uint16_t)h << 8);
    }
  }

  String json = "{";
  json += "\"i2cConnected\":" + String(err == 0 ? "true" : "false") + ",";
  json += "\"i2cError\":" + String(err) + ",";
  json += "\"pcaMode1\":\"0x" + String(mode1, HEX) + "\",";
  json += "\"ch1PwmCounts\":" + String(ch1_off) + ",";
  json += "\"ch1PulseUs\":" + String((float)ch1_off * (20000.0f / 4096.0f), 1) + ",";
  json += "\"currentAngle2\":" + String(currentAngleFloat2, 1);
  json += "}";
  server.send(200, "application/json", json);
}

void handleTwitch() {
  activeMode = MODE_IDLE;
  setServo2(s2ForwardTarget);
  delay(150);
  setServo2((float)homeAngle2);
  server.send(200, "application/json", "{\"status\":\"ok\",\"twitch\":\"done\"}");
}

// =============================================================================
// 5. Setup & Main Loop
// =============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println("\n========================================================");
  Serial.println("  BIPED LEG (CH 1) & HAND SERVO 4 (CH 3) STUDIO");
  Serial.println("========================================================");

  prefs.begin("servo_cal", false);
  homeAngle1 = prefs.getInt("home1", 94);
  homeAngle3 = prefs.getInt("home3", 74);
  homeAngle4 = prefs.getInt("home4", 75);
  s4ForwardPeak = prefs.getFloat("s4_fwd", 85.0f);
  s4BackwardPeak = prefs.getFloat("s4_back", 71.0f);
  s4DurationMs = prefs.getULong("s4_dur", 1200);

  // Configured: Two-step Forward (84 -> 71 -> 73) & Backward (71 -> 84 -> 79), Home / Current = 75
  s2MinLimit       = 70.0f;
  s2MaxLimit       = 85.0f;
  s2BackwardPeak   = 84.0f;
  s2BackwardTarget = 79.0f;
  s2ForwardPeak    = 71.0f;
  s2ForwardTarget  = 73.0f;
  strokeDurationMs = 700;
  homeAngle2       = 75;
  prefs.putInt("home2", 75);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ_HZ);
  delay(100);

  // Explicitly turn off PWM on Servo 1 & Servo 3 - no instructions sent
  pwm.setPWM(CH_SERVO_1, 0, 0);
  pwm.setPWM(CH_SERVO_3_A, 0, 0);
  pwm.setPWM(CH_SERVO_3_B, 0, 0);

  // Set calibrated home (only Servo 2 moves)
  applyHome();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);

  // wifiMulti.addAP("YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD");
  // wifiMulti.addAP("YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD");
  // wifiMulti.addAP("YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD");

  unsigned long t0 = millis();
  while (wifiMulti.run() != WL_CONNECTED && millis() - t0 < 3500) {
    delay(200);
  }

  if (MDNS.begin("servos")) {
    MDNS.addService("http", "tcp", 80);
  }

  server.on("/", handleRoot);
  server.on("/set_config", handleSetConfig);
  server.on("/set_s2", handleSetS2);
  server.on("/set_s4", handleSetS4);
  server.on("/s4_forward", handleS4Forward);
  server.on("/s4_backward", handleS4Backward);
  server.on("/s4_home", handleS4Home);
  server.on("/set_s4_config", handleSetS4Config);
  server.on("/set_ik", handleSetIK);
  server.on("/reset_ik", handleResetHomeIK);
  server.on("/hold", handleHold);
  server.on("/hold_position", handleHold);
  server.on("/go", handleGo);
  server.on("/angle", handleGo);
  server.on("/test_sweep", handleTestSweep);
  server.on("/set_servo", handleSetServo);
  server.on("/knee_once", handleKneeOnce);
  server.on("/auto_s2", handleAutoS2);
  server.on("/play_seq", handlePlaySeq);
  server.on("/stop", handleStop);
  server.on("/reset_home", handleResetHome);
  server.on("/save_home", handleSaveHome);
  server.on("/status", handleStatus);
  server.on("/diag", handleDiag);
  server.on("/twitch", handleTwitch);
  server.on("/forward", handleForward);
  server.on("/backward", handleBackward);
  server.begin();
  Serial.println("[HTTP] Server Running on Port 80");
}

void loop() {
  server.handleClient();

  // 50Hz (20ms) Zero-Jerk Quintic Trajectory Engine for Servo 4
  static unsigned long lastS4StepTime = 0;
  if (s4Moving && millis() - lastS4StepTime >= 20) {
    lastS4StepTime = millis();
    unsigned long elapsed = millis() - s4StartTime;
    float u = (float)elapsed / (float)s4DurationMs;
    if (u >= 1.0f) {
      setServo4(s4TargetAngle);
      s4Moving = false;
    } else {
      float s = quinticSmoothstep(u);
      float angle = s4StartAngle + ((s4TargetAngle - s4StartAngle) * s);
      setServo4(angle);
    }
  }

  // 50Hz (20ms) Real-Time Trajectory Engine for Servo 2 ONLY
  if (activeMode != MODE_IDLE && millis() - lastStepTime >= 20) {
    lastStepTime = millis();
    unsigned long elapsed = millis() - strokeStartTime;
    float startAngle = s2BackwardTarget;
    float targetAngle = s2ForwardTarget;
    float delta = targetAngle - startAngle;

    // -------------------------------------------------------------------------
    // 1. FULL STROKE (79 -> 71 -> 73 -> Hold -> 81 -> 79)
    // -------------------------------------------------------------------------
    if (activeMode == MODE_KNEE_ONCE) {
      if (motionPhase == 0) {
        // Forward Step 1: 79 -> 71 (1600ms)
        unsigned long dur1 = (strokeDurationMs * 4) / 5;
        float u = (float)elapsed / (float)dur1;
        if (u >= 1.0f) {
          setServo2(s2ForwardPeak);
          motionPhase = 1;
          strokeStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          setServo2(s2BackwardTarget + ((s2ForwardPeak - s2BackwardTarget) * s));
        }
      } else if (motionPhase == 1) {
        // Forward Step 2: 71 -> 73 (400ms)
        unsigned long dur2 = strokeDurationMs / 5;
        float u = (float)elapsed / (float)dur2;
        if (u >= 1.0f) {
          setServo2(s2ForwardTarget);
          motionPhase = 2;
          pauseStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          setServo2(s2ForwardPeak + ((s2ForwardTarget - s2ForwardPeak) * s));
        }
      } else if (motionPhase == 2) {
        // Pause hold at 73 deg
        if (millis() - pauseStartTime >= holdDurationMs) {
          motionPhase = 3;
          strokeStartTime = millis();
        }
      } else if (motionPhase == 3) {
        // Backward Step 1: 73 -> 81 (1600ms)
        unsigned long dur1 = (strokeDurationMs * 4) / 5;
        float u = (float)elapsed / (float)dur1;
        if (u >= 1.0f) {
          setServo2(s2BackwardPeak);
          motionPhase = 4;
          strokeStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          setServo2(s2ForwardTarget + ((s2BackwardPeak - s2ForwardTarget) * s));
        }
      } else if (motionPhase == 4) {
        // Backward Step 2: 81 -> 79 (400ms)
        unsigned long dur2 = strokeDurationMs / 5;
        float u = (float)elapsed / (float)dur2;
        if (u >= 1.0f) {
          setServo2(s2BackwardTarget);
          activeMode = MODE_IDLE; // STRICT STOP AT 79 DEGREES!
        } else {
          float s = quinticSmoothstep(u);
          setServo2(s2BackwardPeak + ((s2BackwardTarget - s2BackwardPeak) * s));
        }
      }
    }
    // -------------------------------------------------------------------------
    // 2. AUTO-CYCLE (Backward <-> Forward)
    // -------------------------------------------------------------------------
    else if (activeMode == MODE_KNEE_AUTO) {
      if (motionPhase == 0) {
        float u = (float)elapsed / (float)strokeDurationMs;
        if (u >= 1.0f) {
          setServo2(targetAngle);
          motionPhase = 1;
          pauseStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          setServo2(startAngle + (delta * s));
        }
      } else if (motionPhase == 1) {
        if (millis() - pauseStartTime >= 250) {
          motionPhase = 2;
          strokeStartTime = millis();
        }
      } else if (motionPhase == 2) {
        float u = (float)elapsed / (float)strokeDurationMs;
        if (u >= 1.0f) {
          setServo2(startAngle);
          motionPhase = 3;
          pauseStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          setServo2(targetAngle - (delta * s));
        }
      } else if (motionPhase == 3) {
        if (millis() - pauseStartTime >= 250) {
          motionPhase = 0;
          strokeStartTime = millis();
        }
      }
    }
    // -------------------------------------------------------------------------
    // 3. SEQUENCE PLAYBACK (Record & Play Engine)
    // -------------------------------------------------------------------------
    else if (activeMode == MODE_PLAY_SEQUENCE) {
      float u = (float)elapsed / (float)wpDurationMs;
      if (u >= 1.0f) {
        setServo2(wpTargetAngle);
        seqIndex++;
        if (seqIndex >= seqCount) {
          if (seqLoop) {
            seqIndex = 0;
            wpStartAngle = currentAngleFloat2;
            wpTargetAngle = seqPoints[0];
            strokeStartTime = millis();
          } else {
            activeMode = MODE_IDLE;
          }
        } else {
          wpStartAngle = currentAngleFloat2;
          wpTargetAngle = seqPoints[seqIndex];
          strokeStartTime = millis();
        }
      } else {
        float s = quinticSmoothstep(u);
        float angle = wpStartAngle + (wpTargetAngle - wpStartAngle) * s;
        setServo2(angle);
      }
    }
    // -------------------------------------------------------------------------
    // 4. FORWARD / BACKWARD MOVE TO TARGET (ZERO-JERK QUINTIC)
    // -------------------------------------------------------------------------
    else if (activeMode == MODE_MOVE_TO_TARGET) {
      float u = (float)elapsed / (float)strokeDurationMs;
      if (u >= 1.0f) {
        setServo2(targetAngleMove);
        activeMode = MODE_IDLE; // COMPLETE STOP AT TARGET!
      } else {
        float s = quinticSmoothstep(u);
        float angle = startAngleMove + (targetAngleMove - startAngleMove) * s;
        setServo2(angle);
      }
    }
    // -------------------------------------------------------------------------
    // 5. FULL DYNAMIC FORWARD CYCLE: (current -> 81 -> 71 -> 73)
    // -------------------------------------------------------------------------
    else if (activeMode == MODE_FORWARD_TWO_STEP) {
      if (motionPhase == 0) {
        // Step 1: Prep leg to 81 deg (if not already there)
        if (fabsf(startAngleMove - s2BackwardPeak) < 0.8f) {
          motionPhase = 1;
          strokeStartTime = millis();
        } else {
          unsigned long durPrep = 250;
          float u = (float)elapsed / (float)durPrep;
          if (u >= 1.0f) {
            setServo2(s2BackwardPeak);
            motionPhase = 1;
            strokeStartTime = millis();
          } else {
            float s = quinticSmoothstep(u);
            float angle = startAngleMove + (s2BackwardPeak - startAngleMove) * s;
            setServo2(angle);
          }
        }
      } else if (motionPhase == 1) {
        // Step 2: Forward Kick Stroke (81.0 -> 71.0 deg)
        unsigned long durStroke = 400;
        float u = (float)elapsed / (float)durStroke;
        if (u >= 1.0f) {
          setServo2(s2ForwardPeak);
          motionPhase = 2;
          strokeStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          float angle = s2BackwardPeak + (s2ForwardPeak - s2BackwardPeak) * s;
          setServo2(angle);
        }
      } else if (motionPhase == 2) {
        // Step 3: Peak Dwell (60ms cushion at 71.0 deg)
        if (elapsed >= peakDwellMs) {
          motionPhase = 3;
          strokeStartTime = millis();
        } else {
          setServo2(s2ForwardPeak);
        }
      } else if (motionPhase == 3) {
        // Step 4: Settle to Stance Target (71.0 -> 73.0 deg)
        unsigned long durSettle = 180;
        float u = (float)elapsed / (float)durSettle;
        if (u >= 1.0f) {
          setServo2(s2ForwardTarget);
          activeMode = MODE_IDLE; // Complete stop and firm hold at 73.0 deg
        } else {
          float s = quinticSmoothstep(u);
          float angle = s2ForwardPeak + (s2ForwardTarget - s2ForwardPeak) * s;
          setServo2(angle);
        }
      }
    }
    // -------------------------------------------------------------------------
    // 6. FULL DYNAMIC BACKWARD CYCLE: (current -> 71 -> 81 -> 79)
    // -------------------------------------------------------------------------
    else if (activeMode == MODE_BACKWARD_TWO_STEP) {
      if (motionPhase == 0) {
        // Step 1: Prep leg to 71 deg (if not already there, so backward stroke always has full 10 deg travel!)
        if (fabsf(startAngleMove - s2ForwardPeak) < 0.8f) {
          motionPhase = 1;
          strokeStartTime = millis();
        } else {
          unsigned long durPrep = 250;
          float u = (float)elapsed / (float)durPrep;
          if (u >= 1.0f) {
            setServo2(s2ForwardPeak);
            motionPhase = 1;
            strokeStartTime = millis();
          } else {
            float s = quinticSmoothstep(u);
            float angle = startAngleMove + (s2ForwardPeak - startAngleMove) * s;
            setServo2(angle);
          }
        }
      } else if (motionPhase == 1) {
        // Step 2: Backward Power Stroke (71.0 -> 81.0 deg)
        unsigned long durStroke = 400;
        float u = (float)elapsed / (float)durStroke;
        if (u >= 1.0f) {
          setServo2(s2BackwardPeak);
          motionPhase = 2;
          strokeStartTime = millis();
        } else {
          float s = quinticSmoothstep(u);
          float angle = s2ForwardPeak + (s2BackwardPeak - s2ForwardPeak) * s;
          setServo2(angle);
        }
      } else if (motionPhase == 2) {
        // Step 3: Peak Dwell (60ms cushion at 81.0 deg)
        if (elapsed >= peakDwellMs) {
          motionPhase = 3;
          strokeStartTime = millis();
        } else {
          setServo2(s2BackwardPeak);
        }
      } else if (motionPhase == 3) {
        // Step 4: Settle to Backward Target (81.0 -> 79.0 deg)
        unsigned long durSettle = 180;
        float u = (float)elapsed / (float)durSettle;
        if (u >= 1.0f) {
          setServo2(s2BackwardTarget);
          activeMode = MODE_IDLE; // Complete stop and firm hold at 79.0 deg
        } else {
          float s = quinticSmoothstep(u);
          float angle = s2BackwardPeak + (s2BackwardTarget - s2BackwardPeak) * s;
          setServo2(angle);
        }
      }
    }
  }

  // WiFi keep-alive
  static unsigned long lastWifiCheck = 0;
  if (millis() - lastWifiCheck > 3000) {
    lastWifiCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      wifiMulti.run();
    }
  }
}
