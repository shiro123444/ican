"""Exercise the real serial helper on a pseudo-terminal only, without ROS."""

import ctypes
import os
import pty
import select
import struct
import subprocess
import sys
import tempfile
import termios
from pathlib import Path


def receive(fd, size):
    data = bytearray()
    while len(data) < size and select.select([fd], [], [], 0.5)[0]:
        data.extend(os.read(fd, size - len(data)))
    return bytes(data)


def check(source):
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp) / "serial.so"
        subprocess.run(["c++", "-std=c++17", "-shared", "-fPIC", source, "-o", lib],
                       check=True)
        driver = ctypes.CDLL(str(lib))
        driver.art_racecar_init.argtypes = (ctypes.c_int, ctypes.c_char_p)
        driver.send_cmd.argtypes = (ctypes.c_uint16, ctypes.c_uint16)
        driver.send_cmd.restype = ctypes.c_ubyte
        master, slave = pty.openpty()
        try:
            flags = termios.tcgetattr(slave)
            flags[0] |= (termios.IXON | termios.IXOFF | termios.ICRNL |
                         termios.INLCR | termios.ISTRIP | termios.PARMRK)
            termios.tcsetattr(slave, termios.TCSANOW, flags)
            assert driver.art_racecar_init(38400, os.fsencode(os.ttyname(slave))) == 0
            assert termios.tcgetattr(slave)[4:6] == [termios.B38400] * 2
            for motor, servo in [(1500, 1500), (1549, 1500), (1553, 1500),
                                 (1555, 1511), (1395, 1524), (1500, 1489)]:
                body = struct.pack("<HH", motor, servo)
                packet = bytes([0xAA]) + body + bytes([sum(body) % 256, 0x55])
                assert driver.send_cmd(motor, servo) == 0
                assert receive(master, 7) == packet
                os.write(master, packet)
                assert receive(slave, 7) == packet
        finally:
            os.close(slave)
            os.close(master)


if __name__ == "__main__":
    src = Path(__file__).resolve().parents[1] / "tools/racecar_driver/art_racecar_driver.cpp"
    check(Path(sys.argv[1]) if len(sys.argv) > 1 else src)
    print("PASS: six binary frame round trips on a pseudo-terminal")
