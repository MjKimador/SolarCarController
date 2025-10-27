#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <ESP32Servo.h>

/* -------------------- Pins -------------------- */
// LDRs for solar tracking
const int LDR_LT = 34;
const int LDR_RT = 33;
const int LDR_LD = 35;
const int LDR_RD = 32;

// Servos
const int SERVO_H_PIN = 13;
const int SERVO_V_PIN = 14;
const int STEERING_PIN = 15;
const int LED_PIN = 2;

// Motor driver (rear-wheel drive)
#define RPWM 18
#define LPWM 5
#define REN  19
#define LEN  21

/* -------------------- Servo objects -------------------- */
Servo servoH, servoV, steeringServo;

/* -------- Neutral & tuning -------- */
int NEUTRAL_US_H = 1500;
int NEUTRAL_US_V = 1500;
const int TOL_COUNTS = 90;
const int MAX_DELTA_US = 250;
const int BASE_SPEED_US = 50;

/* -------------------- Steering ------------------- */
int centerAngle = 90;
int stepAngle   = 30;
int currentAngle = centerAngle;
const int MIN_ANGLE = 30;
const int MAX_ANGLE = 150;

/* -------------------- Motor Control Settings -------------------- */
const int maxDuty = 55;      // Max PWM (0–255)
const int rampStep = 5;      // Step increment per cycle
const int rampDelayMs = 35;  // Delay per step (controls ramp speed)
const int lockoutDelayMs = 500; // 2s lockout for safety

int currentDuty = 0;         
bool forwardHeld = false;
bool reverseHeld = false;
char motorDir = 'S';          // F=Forward, B=Backward, S=Stopped
bool commandLocked = false;
unsigned long lockoutStart = 0;

/* -------------------- BLE Setup -------------------- */
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
BLECharacteristic* pTxChar = nullptr;

bool trackingEnabled = false;

/* -------------------- Helper: Send BLE Message -------------------- */
void notify(const String& msg) {
  if (!pTxChar) return;
  pTxChar->setValue(msg.c_str());
  pTxChar->notify();
}

/* -------------------- Apply Motor PWM -------------------- */
void applyMotor(int duty, char dir) {
  duty = constrain(duty, 0, maxDuty);

  if (dir == 'F') {
    analogWrite(LPWM, 0);
    analogWrite(RPWM, duty);
  } 
  else if (dir == 'B') {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, duty);
  } 
  else {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, 0);
  }

  int percent = map(duty, 0, maxDuty, 0, 100);
  String msg = "SPD:" + String(percent) + "% DIR:" + String(dir);
  notify(msg);
}

/* -------------------- BLE Command Handler -------------------- */
class RxCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String cmd = pChar->getValue();
    cmd.trim();

    // Forward/Reverse commands
    if (cmd == "FH") {        // Forward hold
      if (!commandLocked) {
        forwardHeld = true;
        reverseHeld = false;
        motorDir = 'F';
        notify("Forward hold active");
      }
    } 
    else if (cmd == "FR") {   // Forward release
      forwardHeld = false;
      lockoutStart = millis();
      commandLocked = true;
      notify("Forward released → ramping down + lockout 2s");
    } 
    else if (cmd == "BH") {   // Reverse hold
      if (!commandLocked) {
        reverseHeld = true;
        forwardHeld = false;
        motorDir = 'B';
        notify("Reverse hold active");
      }
    } 
    else if (cmd == "BR") {   // Reverse release
      reverseHeld = false;
      lockoutStart = millis();
      commandLocked = true;
      notify("Reverse released → ramping down + lockout 2s");
    } 
    else if (cmd == "S" || cmd == "B") {  // Stop command
      forwardHeld = false;
      reverseHeld = false;
      currentDuty = 0;
      applyMotor(0, 'S');
      motorDir = 'S';
      notify("Immediate stop");
    }

    // Solar tracking controls
    else if (cmd == "TRACK_ON") {
      trackingEnabled = true;
      digitalWrite(LED_PIN, HIGH);
      notify("Tracking Started");
    } 
    else if (cmd == "TRACK_OFF") {
      trackingEnabled = false;
      digitalWrite(LED_PIN, LOW);
      servoH.writeMicroseconds(NEUTRAL_US_H);
      servoV.writeMicroseconds(NEUTRAL_US_V);
      notify("Tracking Stopped");
    }

    // Steering controls
    else if (cmd == "LEFT") {
      currentAngle = max(MIN_ANGLE, currentAngle - stepAngle);
      steeringServo.write(currentAngle);
      notify("Steering LEFT");
    } 
    else if (cmd == "RIGHT") {
      currentAngle = min(MAX_ANGLE, currentAngle + stepAngle);
      steeringServo.write(currentAngle);
      notify("Steering RIGHT");
    } 
    else if (cmd == "CENTER") {
      currentAngle = centerAngle;
      steeringServo.write(currentAngle);
      notify("Steering CENTER");
    }
  }
};

/* -------------------- Setup ---------------------------- */
void setup() {
  Serial.begin(115200);

  // Servos
  servoH.attach(SERVO_H_PIN);
  servoV.attach(SERVO_V_PIN);
  steeringServo.attach(STEERING_PIN);
  servoH.writeMicroseconds(NEUTRAL_US_H);
  servoV.writeMicroseconds(NEUTRAL_US_V);
  steeringServo.write(centerAngle);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Motor setup
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(REN, OUTPUT);
  pinMode(LEN, OUTPUT);
  digitalWrite(REN, HIGH);
  digitalWrite(LEN, HIGH);
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);

  // BLE setup
  BLEDevice::init("ESP32-SolarCar");
  BLEServer* pServer = BLEDevice::createServer();
  BLEService* pService = pServer->createService(SERVICE_UUID);

  pTxChar = pService->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());

  BLECharacteristic* pRxChar = pService->createCharacteristic(RX_UUID, BLECharacteristic::PROPERTY_WRITE);
  pRxChar->setCallbacks(new RxCallback());
  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  BLEDevice::startAdvertising();

  Serial.println("✅ BLE SolarCar ready — hold-to-run motor control, steering, and tracking active.");
}

/* -------------------- Loop ----------------------------- */
void loop() {
  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate < rampDelayMs) return;
  lastUpdate = millis();

  // Unlock commands after delay (but only if stopped)
  if (commandLocked && millis() - lockoutStart >= lockoutDelayMs) {
    commandLocked = false;
    notify("✅ Commands unlocked, ready for input");
  }

  // ----- Motor behavior -----
  if (forwardHeld && !reverseHeld) {
    if (currentDuty < maxDuty) currentDuty += rampStep;
    applyMotor(currentDuty, 'F');
  }
  else if (reverseHeld && !forwardHeld) {
    if (currentDuty < maxDuty) currentDuty += rampStep;
    applyMotor(currentDuty, 'B');
  }
  else {
    // no button held → immediately ramp down regardless of lockout
    if (currentDuty > 0) {
      currentDuty -= rampStep;
      applyMotor(currentDuty, motorDir);
    } else {
      currentDuty = 0;
      applyMotor(0, 'S');
      motorDir = 'S';
    }
  }

  // ----- Solar tracking -----
  if (!trackingEnabled) return;

  int lt = analogRead(LDR_LT);
  int rt = analogRead(LDR_RT);
  int ld = analogRead(LDR_LD);
  int rd = analogRead(LDR_RD);

  int topAvg = (lt + rt) / 2;
  int botAvg = (ld + rd) / 2;
  int leftAvg = (lt + ld) / 2;
  int rightAvg = (rt + rd) / 2;

  int vertErr = topAvg - botAvg;
  int horzErr = leftAvg - rightAvg;

  if (abs(vertErr) > TOL_COUNTS) {
    int delta = constrain(BASE_SPEED_US + map(abs(vertErr), 0, 4095, 0, MAX_DELTA_US), 0, MAX_DELTA_US);
    if (vertErr > 0) servoV.writeMicroseconds(NEUTRAL_US_V - delta);
    else             servoV.writeMicroseconds(NEUTRAL_US_V + delta);
  } else servoV.writeMicroseconds(NEUTRAL_US_V);

  if (abs(horzErr) > TOL_COUNTS) {
    int delta = constrain(BASE_SPEED_US + map(abs(horzErr), 0, 4095, 0, MAX_DELTA_US), 0, MAX_DELTA_US);
    if (horzErr > 0) servoH.writeMicroseconds(NEUTRAL_US_H - delta);
    else             servoH.writeMicroseconds(NEUTRAL_US_H + delta);
  } else servoH.writeMicroseconds(NEUTRAL_US_H);

  delay(100);
}
