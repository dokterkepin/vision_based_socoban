#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <IRremote.hpp>
#include "pins.h"
#include "remote.h"

// Remote control:
//   2 forward, 8 backward, 4 turn left, 6 turn right, 5 stop (hold a button to move)
//   VOL+ / VOL- = speed up / down
//   CH- = cyan LEDs, CH+ = white LEDs

Adafruit_NeoPixel leds(RGB_LED_COUNT, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);

const unsigned long DEADMAN_MS = 300;   // stop if no remote signal for this long
int speedPwm = 150;                     // 0..255
uint8_t driveCmd = 0;                   // current drive button (0 = stopped)
unsigned long lastSignal = 0;

void showColor(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < RGB_LED_COUNT; i++) leds.setPixelColor(i, leds.Color(r, g, b));
  leds.show();
}

// left/right: -255..255, positive = forward
void drive(int left, int right) {
  digitalWrite(MOTOR_L_DIR, left >= 0 ? HIGH : LOW);
  digitalWrite(MOTOR_R_DIR, right >= 0 ? LOW : HIGH);
  analogWrite(MOTOR_L_PWM, abs(left));
  analogWrite(MOTOR_R_PWM, abs(right));
}

void stopMotors() {
  analogWrite(MOTOR_L_PWM, 0);
  analogWrite(MOTOR_R_PWM, 0);
  driveCmd = 0;
}

void applyDrive() {
  switch (driveCmd) {
    case IR_2: drive(speedPwm, speedPwm); break;
    case IR_8: drive(-speedPwm, -speedPwm); break;
    case IR_4: drive(-speedPwm, speedPwm); break;
    case IR_6: drive(speedPwm, -speedPwm); break;
    default: stopMotors();
  }
}

void handleButton(uint8_t cmd) {
  switch (cmd) {
    case IR_2: case IR_8: case IR_4: case IR_6:
      driveCmd = cmd; applyDrive(); break;
    case IR_5: stopMotors(); break;
    case IR_VOL_PLUS:  speedPwm = min(255, speedPwm + 25); Serial.print("speed "); Serial.println(speedPwm); break;
    case IR_VOL_MINUS: speedPwm = max(80, speedPwm - 25);  Serial.print("speed "); Serial.println(speedPwm); break;
    case IR_CH_MINUS:  showColor(0, 255, 255); break;     // cyan
    case IR_CH_PLUS:   showColor(255, 255, 255); break;   // white
  }
}

// PC serial commands (9600 baud), same actions as the remote:
//   F forward, B backward, L turn left, R turn right, S stop, V<80..255> set speed (e.g. V150\n)
// Motion commands must be repeated at least every DEADMAN_MS or the robot stops.
int pendingSpeed = -1;                  // >= 0 while parsing a V<number>

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (pendingSpeed >= 0) {
      if (c >= '0' && c <= '9') { pendingSpeed = min(255, pendingSpeed * 10 + (c - '0')); continue; }
      speedPwm = constrain(pendingSpeed, 80, 255);
      pendingSpeed = -1;
      Serial.print("speed "); Serial.println(speedPwm);
      if (driveCmd != 0) applyDrive();
    }
    switch (c) {
      case 'F': handleButton(IR_2); lastSignal = millis(); break;
      case 'B': handleButton(IR_8); lastSignal = millis(); break;
      case 'L': handleButton(IR_4); lastSignal = millis(); break;
      case 'R': handleButton(IR_6); lastSignal = millis(); break;
      case 'S': stopMotors(); break;
      case 'V': pendingSpeed = 0; break;
    }
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(MOTOR_L_PWM, OUTPUT); pinMode(MOTOR_L_DIR, OUTPUT);
  pinMode(MOTOR_R_PWM, OUTPUT); pinMode(MOTOR_R_DIR, OUTPUT);
  stopMotors();
  leds.begin();
  leds.setBrightness(60);
  showColor(0, 255, 255);               // start cyan
  IrReceiver.begin(IR_RECEIVER_PIN);
  Serial.println("Ready. 2/8/4/6 drive, 5 stop, VOL+/- speed, CH- cyan, CH+ white");
}

void loop() {
  if (IrReceiver.decode()) {
    if (IrReceiver.decodedIRData.protocol == NEC) {
      lastSignal = millis();
      if (!(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
        handleButton(IrReceiver.decodedIRData.command);
      }
    }
    IrReceiver.resume();
  }
  handleSerial();
  if (driveCmd != 0 && millis() - lastSignal > DEADMAN_MS) stopMotors();
}
