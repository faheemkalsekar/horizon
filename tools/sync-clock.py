"""Set the flight sim's UTC clock over its USB serial port."""
import os
import select
import sys
import termios
import time

port = os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
try:
    settings = termios.tcgetattr(port)
    settings[0] = settings[1] = settings[3] = 0
    settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    settings[4] = settings[5] = termios.B115200
    termios.tcsetattr(port, termios.TCSANOW, settings)
    time.sleep(0.5)
    os.write(port, f"D{int(time.time())}\n".encode())
    response = b""
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        if select.select([port], [], [], 0.25)[0]:
            chunk = os.read(port, 4096)
            if not chunk:
                break
            response = (response + chunk)[-8192:]
            if b"Daily clock synced" in response:
                print("Daily clock synced")
                break
    else:
        response = b""
    if b"Daily clock synced" not in response:
        sys.exit("The board did not confirm clock sync.")
finally:
    os.close(port)
