#include "HomeSpan.h"
#include <ESP32Servo.h>
#include <IRremote.h>
#include <Preferences.h>

// -------------------- PINS --------------------
#define IR_RECEIVE_PIN 35
#define SERVO_PIN 27
#define RED_LED_PIN 2
#define GREEN_LED_PIN 4

// -------------------- IR COMMANDS --------------------
#define UP_COMMAND 0x18
#define DOWN_COMMAND 0x52 
#define STOP_COMMAND 0x16
#define CALIBRATE_COMMAND 0x0D  // #

Servo servo;
Preferences prefs;

// -------------------- SERVO --------------------
int STOP = 1525;
int OPEN_SPEED  = 1780;
int CLOSE_SPEED = 1200;

// -------------------- TIMING --------------------
unsigned long OPEN_TIME  = 7000;
unsigned long CLOSE_TIME = 6000;
unsigned long CLOSE_MARGIN = 300;

// -------------------- STATE --------------------
unsigned long moveStart = 0;
bool movingOpen = false;
bool movingClose = false;
bool isMoving = false;

bool isFullyOpen = false;
bool isFullyClosed = true;
bool needsResync = false;

// -------------------- CALIBRATION --------------------
bool calibrationMode = false;
bool calibratingOpen = false;
bool calibratingClose = false;
unsigned long calibStart = 0;
unsigned long lastIRTime = 0;
const int HOLD_TIMEOUT = 150;

// -------------------- DEBOUNCE --------------------
unsigned long lastCalibToggle = 0;
const int CALIB_DEBOUNCE = 500;

// -------------------- HOMEKIT --------------------
Characteristic::On *openPower;
Characteristic::On *closePower;

bool resetPending = false;
unsigned long resetTime = 0;

// -------------------- CONTROL --------------------

void openBlinds() {
  if (isMoving || isFullyOpen || needsResync || calibrationMode) return;

  Serial.println("AUTO OPEN");

  servo.writeMicroseconds(OPEN_SPEED);

  moveStart = millis();
  movingOpen = true;
  movingClose = false;
  isMoving = true;

  isFullyClosed = false;
}

void closeBlinds() {
  if (isMoving || isFullyClosed || calibrationMode) return;

  Serial.println("AUTO CLOSE (RESET)");

  servo.writeMicroseconds(CLOSE_SPEED);

  moveStart = millis();
  movingClose = true;
  movingOpen = false;
  isMoving = true;

  isFullyOpen = false;
}

void stopBlinds() {
  servo.writeMicroseconds(STOP);

  movingOpen = false;
  movingClose = false;
  isMoving = false;
}

// -------------------- HOMEKIT SWITCHES --------------------

struct OpenSwitch : Service::Switch {
  OpenSwitch() : Service::Switch() {
    openPower = new Characteristic::On();
  }

  boolean update() {
    if (openPower->getNewVal()) {
      openBlinds();

      resetPending = true;
      resetTime = millis();
    }
    return true;
  }
};

struct CloseSwitch : Service::Switch {
  CloseSwitch() : Service::Switch() {
    closePower = new Characteristic::On();
  }

  boolean update() {
    if (closePower->getNewVal()) {
      closeBlinds();

      resetPending = true;
      resetTime = millis();
    }
    return true;
  }
};

// -------------------- SETUP --------------------

void setup() {
  Serial.begin(115200);
  delay(2000);

  IrReceiver.begin(IR_RECEIVE_PIN, ENABLE_LED_FEEDBACK);

  // LED setup
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(GREEN_LED_PIN, HIGH);

  // Load saved calibration
  prefs.begin("blinds", false);
  OPEN_TIME  = prefs.getULong("open", 7000);
  CLOSE_TIME = prefs.getULong("close", 6000);

  Serial.println("Loaded saved values:");
  Serial.println(OPEN_TIME);
  Serial.println(CLOSE_TIME);

  homeSpan.setPairingCode("11122333");
  homeSpan.begin(Category::Switches, "Blind 1");

  servo.attach(SERVO_PIN);
  stopBlinds();

  new SpanAccessory();
    new Service::AccessoryInformation();
      new Characteristic::Name("Blind 1");

    new OpenSwitch();
    new CloseSwitch();

  Serial.println("System Ready!");
}

// -------------------- LOOP --------------------

void loop() {
  homeSpan.poll();

  // ---------- IR INPUT ----------
  if (IrReceiver.decode()) {

    int command = IrReceiver.decodedIRData.command;
    lastIRTime = millis();

    Serial.print("IR Command: ");
    Serial.println(command);

    // ---------- CALIBRATION TOGGLE ----------
    if (command == CALIBRATE_COMMAND) {

      if (millis() - lastCalibToggle < CALIB_DEBOUNCE) {
        IrReceiver.resume();
        return;
      }

      lastCalibToggle = millis();
      calibrationMode = !calibrationMode;

      Serial.println(calibrationMode ? "ENTER CAL MODE" : "EXIT CAL MODE");

      stopBlinds();
      calibratingOpen = false;
      calibratingClose = false;

      if (calibrationMode) {
        digitalWrite(RED_LED_PIN, HIGH);
        digitalWrite(GREEN_LED_PIN, LOW);
      } else {
        digitalWrite(RED_LED_PIN, LOW);
        digitalWrite(GREEN_LED_PIN, HIGH);

        needsResync = false;
        isFullyOpen = false;
        isFullyClosed = false;
      }

      IrReceiver.resume();
      return;
    }

    // ---------- CALIBRATION MODE ----------
    if (calibrationMode) {

      if (command == UP_COMMAND && !calibratingOpen) {
        servo.writeMicroseconds(OPEN_SPEED);
        calibStart = millis();
        calibratingOpen = true;
        calibratingClose = false;
      }

      if (command == DOWN_COMMAND && !calibratingClose) {
        servo.writeMicroseconds(CLOSE_SPEED);
        calibStart = millis();
        calibratingClose = true;
        calibratingOpen = false;
      }

      IrReceiver.resume();
      return;
    }

    // ---------- NORMAL MODE ----------
    if (command == UP_COMMAND) openBlinds();
    if (command == DOWN_COMMAND) closeBlinds();

    if (command == STOP_COMMAND) {
      stopBlinds();
      needsResync = true;
      isFullyOpen = false;
      isFullyClosed = false;
    }

    IrReceiver.resume();
  }

  // ---------- CALIBRATION HOLD ----------
  if (calibrationMode) {

    if (calibratingOpen && millis() - lastIRTime > HOLD_TIMEOUT) {
      OPEN_TIME = millis() - calibStart;
      prefs.putULong("open", OPEN_TIME);

      Serial.println("OPEN saved");

      stopBlinds();
      calibratingOpen = false;
    }

    if (calibratingClose && millis() - lastIRTime > HOLD_TIMEOUT) {
      CLOSE_TIME = millis() - calibStart;
      prefs.putULong("close", CLOSE_TIME);

      Serial.println("CLOSE saved");

      stopBlinds();
      calibratingClose = false;
    }
  }

  // ---------- AUTO STOP ----------
  if (movingOpen && millis() - moveStart > OPEN_TIME) {
    stopBlinds();
    isFullyOpen = true;
    isFullyClosed = false;
    needsResync = false;
  }

  if (movingClose && millis() - moveStart > (CLOSE_TIME + CLOSE_MARGIN)) {
    stopBlinds();
    isFullyClosed = true;
    isFullyOpen = false;
    needsResync = false;
  }

  // ---------- HOMEKIT RESET ----------
  if (resetPending && millis() - resetTime > 200) {
    openPower->setVal(false, true);
    closePower->setVal(false, true);
    resetPending = false;
  }
}