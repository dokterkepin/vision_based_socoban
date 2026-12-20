"""Serial link to the CBOT (Arduino Uno firmware in src/main.cpp).

Commands (9600 baud): F forward, B backward, L turn left, R turn right, S stop, V<80..255> speed.
The firmware stops the motors by itself if no motion command arrives for 300 ms, so
motion commands must be re-sent every frame while moving.
"""

import time

import serial


class Robot:
    def __init__(self, port="/dev/ttyUSB0", baud=9600, speed=120):
        self.port, self.baud, self.speed = port, baud, speed
        self.last = "S"
        self._open()

    def _open(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
        time.sleep(2.5)                      # opening the port resets the Uno
        self.ser.reset_input_buffer()
        self.set_speed(self.speed)
        self.ser.write(b"S")

    def set_speed(self, speed):
        self.speed = int(speed)
        self.ser.write(f"V{self.speed}\n".encode())

    def send(self, cmd):
        """cmd in 'FBLRS'. Call every frame while moving (firmware deadman = 300 ms)."""
        assert cmd in "FBLRS"
        try:
            self.ser.write(cmd.encode())
            self.last = cmd
        except (serial.SerialException, OSError):
            self._reconnect()

    def _reconnect(self, seconds=10):
        """USB glitch: the robot stops by itself (firmware deadman); try to get the port back."""
        print("robot serial link lost - robot stops by itself, trying to reconnect ...")
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            time.sleep(1.0)
            try:
                self._open()
                self.last = "S"
                print("robot serial link restored")
                return
            except (serial.SerialException, OSError):
                continue
        raise RuntimeError("robot serial link lost and did not come back (check the USB cable)")

    def stop(self):
        self.send("S")

    def close(self):
        try:
            self.ser.write(b"SS")            # never try to reconnect while shutting down
        except (serial.SerialException, OSError):
            pass
        finally:
            try:
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
