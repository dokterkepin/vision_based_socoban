"""Serial link to the CBOT (Arduino Uno firmware in src/main.cpp).

Commands (9600 baud): F forward, B backward, L turn left, R turn right, S stop, V<80..255> speed.
The firmware stops the motors by itself if no motion command arrives for 300 ms, so
motion commands must be re-sent every frame while moving.
"""

import time

import serial


class Robot:
    def __init__(self, port="/dev/ttyUSB0", baud=9600, speed=120):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(2.5)                      # opening the port resets the Uno
        self.ser.reset_input_buffer()
        self.last = "S"
        self.set_speed(speed)
        self.stop()

    def set_speed(self, speed):
        self.ser.write(f"V{int(speed)}\n".encode())

    def send(self, cmd):
        """cmd in 'FBLRS'. Call every frame while moving (firmware deadman = 300 ms)."""
        assert cmd in "FBLRS"
        self.ser.write(cmd.encode())
        self.last = cmd

    def stop(self):
        self.send("S")

    def close(self):
        try:
            self.stop()
            self.stop()
        finally:
            self.ser.close()
