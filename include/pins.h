#pragma once
// CBOT car pin map (verified by testing with the pin finder sketch)

// Motors (driver's point of view)
#define MOTOR_L_PWM 6   // left wheel speed
#define MOTOR_L_DIR 4   // HIGH = forward, LOW = backward
#define MOTOR_R_PWM 5   // right wheel speed
#define MOTOR_R_DIR 7   // LOW = forward, HIGH = backward

// Buzzer
#define BUZZER_PIN 8

// Line tracker in PORT 2 (verified): 0 = white, 1 = black. Pins depend on the port it is plugged into.
#define LINE_LEFT  10
#define LINE_RIGHT 9
// (Other ports gave different pins, e.g. port 4:2 showed the left sensor on A1 only.)

// Onboard analog-only pins (verified). Use analogRead(6)/analogRead(7); A6/A7 are not defined on the Uno core.
#define LIGHT_SENSOR_ADC 6   // ~20 in room light, higher = brighter (phone light gave ~260)
#define BUTTON_ADC       7   // 1023 = not pressed, ~0 = pressed

// RGB LEDs on the cat-ear board: 2x WS2812 on D13 (verified incl. colour order: Adafruit_NeoPixel with NEO_GRB + NEO_KHZ800).
// Cat-ear board must be in PORT 1 for D12/D13 (verified). It did NOT work in port 4:2.
// The manual says port 3, but port 3 would use different pins (untested).
#define RGB_LED_PIN 13
#define RGB_LED_COUNT 2

// Ultrasonic (verified): ONE wire for trigger and echo on D12 (cat-ear board in port 1).
// Send a 10us HIGH pulse, switch the pin to INPUT, pulseIn(HIGH): distance_cm = microseconds / 58.
// (D12 is no longer shared with the line tracker now that it uses D9/D10.)
#define ULTRASONIC_PIN 12

// IR receiver (verified): D2, idles HIGH, pulses LOW when the remote sends. Black dome next to the buzzer.
#define IR_RECEIVER_PIN 2

// No servo fitted on this robot.
