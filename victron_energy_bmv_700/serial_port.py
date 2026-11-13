"""Nonblocking Linux serial transport using the Python standard library."""
import os
import termios


class SerialPort:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = termios.B19200
            attrs[5] = termios.B19200
            attrs[6][termios.VMIN] = 1
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except Exception:
            os.close(self.fd)
            raise

    def read(self):
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return None

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
