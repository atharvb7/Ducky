"""Give the camera board your Wi-Fi. The password stays hidden while you type and goes only into the board.
python3 set_wifi.py        (board plugged in by USB)"""
import getpass, glob, sys, time
import serial

ports = sys.argv[1:] or sorted(glob.glob("/dev/ttyACM*"))
if not ports:
    sys.exit("Board not found. Plug the XIAO in with a USB cable that carries data.")
try:
    s = serial.Serial(ports[0], 115200, timeout=0.3)
except serial.SerialException:
    sys.exit("The board is busy. Close other programs that use it, then try again.")


def until(words, limit):
    end = time.time() + limit
    while time.time() < end:
        line = s.readline().decode(errors="replace").strip()
        for w in words:
            if w in line:
                return line
    return ""


name = input("Wi-Fi name (2.4 GHz): ").strip()
password = getpass.getpass("Wi-Fi password (hidden while you type): ")
if not name or len(name.encode()) > 32 or len(password.encode()) > 63:
    sys.exit("The name must have 1-32 characters and the password at most 63.")
s.write(b"\n")
time.sleep(0.3)
s.reset_input_buffer()
s.write(b"wifi\n")
if not until(["NAME?"], 5):
    sys.exit("The board does not answer. Unplug it, plug it in again, wait 5 seconds and try again.")
s.write(name.encode() + b"\n")
until(["PASSWORD?"], 5)
s.write(password.encode() + b"\n")
if not until(["SAVED"], 5):
    sys.exit("The board could not save it.")
print("Saved in the board. Connecting, up to 25 seconds...")
line = until(["WIFI OK", "name not found", "password refused"], 25)
print(line or "Not connected yet. Check the name and password and run this again.")
