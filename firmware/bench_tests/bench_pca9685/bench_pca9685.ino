/**
 * @file bench_pca9685.ino
 * @brief Servo Calibration Tool: GOOUUU V1.5 ESP32-S3-CAM + PCA9685 (6 Servos).
 * 
 * Hardware:
 *   - PCA9685 16-channel 12-bit PWM driver (address 0x40)
 *   - Logic VCC: Connected strictly to ESP32-S3-CAM 3V3 pin (NOT 5V!)
 *   - Servo V+:  Connected to S-20-5 5.0V 4A PSU via green screw terminal
 *   - Wire SDA:  GPIO 1 (G1), SCL: GPIO 2 (G2)  [Free on GOOUUU V1.5]
 *   - Channels 0 to 4: Arm Joints 1-5; Channel 5: Gripper
 * 
 * Serial Commands (115200 baud, Newline):
 *   c             -> Move ALL 6 servos to 0 deg (1500 us) for servo horn mounting
 *   s <ch> <deg>  -> Move channel (0-5) to angle in degrees (with smooth slew)
 *   u <ch> <us>   -> Direct pulse width test in microseconds (500-2500 us) to find mechanical limits
 *   w             -> Toggle gentle 1-by-1 sweep demo (low current draw for 4A PSU)
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Verified Free I2C Pins on GOOUUU V1.5 ESP32-S3-CAM
static const uint8_t PIN_ROBOT_SDA = 1; // G1
static const uint8_t PIN_ROBOT_SCL = 2; // G2

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVO_FREQ 50
#define NUM_SERVOS 6

const uint16_t US_MIN = 500;
const uint16_t US_MAX = 2500;

struct JointLimit {
    float min_deg;
    float max_deg;
};

const JointLimit LIMITS[NUM_SERVOS] = {
    {-90.0f, +90.0f}, // Ch 0: Joint 1 Base Yaw
    {-60.0f, +85.0f}, // Ch 1: Joint 2 Shoulder Pitch
    {-80.0f, +75.0f}, // Ch 2: Joint 3 Elbow Pitch
    {-90.0f, +90.0f}, // Ch 3: Joint 4 Wrist Pitch
    {-90.0f, +90.0f}, // Ch 4: Joint 5 Wrist Roll
    {  0.0f, +90.0f}  // Ch 5: Joint 6 Gripper Jaw (0=closed, 90=open)
};

struct ServoProfile {
    float current_pos_deg;
    float current_vel_deg_s;
    float target_pos_deg;
    float max_vel_deg_s;
    float max_acc_deg_s2;
    bool  raw_override;
};

ServoProfile servos[NUM_SERVOS];
bool sweepEnabled = false;

uint16_t usToCounts(uint16_t microsec) {
    return (uint16_t)((microsec * 4096UL) / 20000UL);
}

uint16_t degToUs(uint8_t jointIdx, float angleDeg) {
    float clamped = constrain(angleDeg, LIMITS[jointIdx].min_deg, LIMITS[jointIdx].max_deg);
    float span = LIMITS[jointIdx].max_deg - LIMITS[jointIdx].min_deg;
    if (span <= 0.0f) span = 1.0f;
    float frac = (clamped - LIMITS[jointIdx].min_deg) / span;
    return (uint16_t)(US_MIN + frac * (US_MAX - US_MIN));
}

void updateMotionProfiles(float dt) {
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (servos[i].raw_override) continue;

        float err = servos[i].target_pos_deg - servos[i].current_pos_deg;
        if (fabs(err) < 0.1f) {
            servos[i].current_pos_deg = servos[i].target_pos_deg;
            servos[i].current_vel_deg_s = 0.0f;
        } else {
            float dir = (err > 0) ? 1.0f : -1.0f;
            float stopDist = (servos[i].current_vel_deg_s * servos[i].current_vel_deg_s) / (2.0f * servos[i].max_acc_deg_s2);
            
            if (fabs(err) <= stopDist && (servos[i].current_vel_deg_s * dir > 0)) {
                servos[i].current_vel_deg_s -= dir * servos[i].max_acc_deg_s2 * dt;
                if (servos[i].current_vel_deg_s * dir < 0.0f) servos[i].current_vel_deg_s = 0.0f;
            } else {
                servos[i].current_vel_deg_s += dir * servos[i].max_acc_deg_s2 * dt;
                if (fabs(servos[i].current_vel_deg_s) > servos[i].max_vel_deg_s) {
                    servos[i].current_vel_deg_s = dir * servos[i].max_vel_deg_s;
                }
            }
            servos[i].current_pos_deg += servos[i].current_vel_deg_s * dt;
        }
        servos[i].current_pos_deg = constrain(servos[i].current_pos_deg, LIMITS[i].min_deg, LIMITS[i].max_deg);
        uint16_t us = degToUs(i, servos[i].current_pos_deg);
        pwm.setPWM(i, 0, usToCounts(us));
    }
}

void centerAllServos() {
    sweepEnabled = false;
    Serial.println("[CAL] Centering servos sequentially (one after the other) at 1500 us...");
    for (int i = 0; i < NUM_SERVOS; i++) {
        servos[i].raw_override = true;
        servos[i].current_pos_deg = (i == 5) ? 45.0f : 0.0f;
        servos[i].target_pos_deg  = servos[i].current_pos_deg;
        pwm.setPWM(i, 0, usToCounts(1500));
        Serial.printf("[CAL] Ch %d -> 1500 us\n", i);
        delay(800); // Wait for each servo to settle before moving the next
    }
    Serial.println("[CAL] All servos centered sequentially at 1500 us! Safe to install servo horns.");
}

void printHelp() {
    Serial.println("\n--- SERVO CALIBRATION COMMANDS ---");
    Serial.println("  c            : Center all servos (1500 us) for mounting horns");
    Serial.println("  s <ch> <deg> : Smoothly move Ch 0..5 to <deg>");
    Serial.println("  u <ch> <us>  : Send raw microseconds (500..2500) to Ch 0..5");
    Serial.println("  w            : Toggle 1-by-1 sweep test");
    Serial.println("----------------------------------");
}

void processSerial() {
    if (!Serial.available()) return;
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) return;

    char cmd = line.charAt(0);
    if (cmd == 'c' || cmd == 'C') {
        centerAllServos();
    } else if (cmd == 'w' || cmd == 'W') {
        sweepEnabled = !sweepEnabled;
        for (int i = 0; i < NUM_SERVOS; i++) servos[i].raw_override = false;
        Serial.printf("[CAL] Sequential Sweep: %s\n", sweepEnabled ? "ON" : "OFF");
    } else if (cmd == 's' || cmd == 'S') {
        int ch = 0;
        float deg = 0.0f;
        if (sscanf(line.c_str() + 1, "%d %f", &ch, &deg) == 2 && ch >= 0 && ch < NUM_SERVOS) {
            sweepEnabled = false;
            servos[ch].raw_override = false;
            servos[ch].target_pos_deg = constrain(deg, LIMITS[ch].min_deg, LIMITS[ch].max_deg);
            Serial.printf("[CAL] Ch %d -> %.1f deg\n", ch, servos[ch].target_pos_deg);
        } else {
            Serial.println("[ERR] Usage: s <ch 0-5> <deg>");
        }
    } else if (cmd == 'u' || cmd == 'U') {
        int ch = 0;
        int us = 1500;
        if (sscanf(line.c_str() + 1, "%d %d", &ch, &us) == 2 && ch >= 0 && ch < NUM_SERVOS) {
            sweepEnabled = false;
            us = constrain(us, 450, 2550);
            servos[ch].raw_override = true;
            pwm.setPWM(ch, 0, usToCounts((uint16_t)us));
            Serial.printf("[CAL] Ch %d raw -> %d us\n", ch, us);
        } else {
            Serial.println("[ERR] Usage: u <ch 0-5> <500..2500>");
        }
    } else {
        printHelp();
    }
}

void setup() {
    Wire.begin(PIN_ROBOT_SDA, PIN_ROBOT_SCL, 100000);
    Wire.beginTransmission(0x40);
    bool pcaOk = (Wire.endTransmission() == 0);
    if (pcaOk) {
        // Silence ALL channels before pwm.begin() so clicking Reset never jerks stale positions
        Wire.beginTransmission(0x40);
        Wire.write((uint8_t)0xFB);
        Wire.write((uint8_t)0x00);
        Wire.endTransmission();

        Wire.beginTransmission(0x40);
        Wire.write((uint8_t)0xFD);
        Wire.write((uint8_t)0x10);
        Wire.endTransmission();
    }

    Serial.begin(115200);
    delay(800);
    Serial.println("=================================================");
    Serial.println("  SERVO CALIBRATION: GOOUUU V1.5 + PCA9685       ");
    Serial.println("=================================================");
    
    if (!pcaOk) {
        Serial.println("[ERROR] PCA9685 not found at 0x40! Check VCC=3V3, SDA=G1, SCL=G2.");
    } else {
        Serial.println("[OK] PCA9685 found at 0x40.");
    }

    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(SERVO_FREQ);
    for (int i = 0; i < NUM_SERVOS; i++) {
        pwm.setPWM(i, 0, 4096);
    }
    delay(100);
    
    for (int i = 0; i < NUM_SERVOS; i++) {
        servos[i].current_pos_deg = (i == 5) ? 45.0f : 0.0f;
        servos[i].current_vel_deg_s = 0.0f;
        servos[i].target_pos_deg = servos[i].current_pos_deg;
        servos[i].max_vel_deg_s = 60.0f;
        servos[i].max_acc_deg_s2 = 120.0f;
        servos[i].raw_override = false;
    }

    centerAllServos();
    printHelp();
}

void loop() {
    static uint32_t lastUpdate = millis();
    static uint32_t lastStepMs = 0;
    static int activeCh = 0;
    static bool sweepPos = true;

    processSerial();

    uint32_t now = millis();
    float dt = (now - lastUpdate) / 1000.0f;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.02f;
    lastUpdate = now;

    // Gentle 1-servo-at-a-time sweep to stay comfortably under S-20-5 4A cap
    if (sweepEnabled && (now - lastStepMs > 1800)) {
        lastStepMs = now;
        if (activeCh == 5) {
            servos[5].target_pos_deg = sweepPos ? 75.0f : 10.0f;
        } else {
            servos[activeCh].target_pos_deg = sweepPos ? +25.0f : -25.0f;
        }
        Serial.printf("[SWEEP] Ch %d -> %.1f deg\n", activeCh, servos[activeCh].target_pos_deg);
        if (!sweepPos) {
            servos[activeCh].target_pos_deg = (activeCh == 5) ? 45.0f : 0.0f;
            activeCh = (activeCh + 1) % NUM_SERVOS;
        }
        sweepPos = !sweepPos;
    }

    updateMotionProfiles(dt);
    delay(20);
}
