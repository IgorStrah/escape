#!/usr/bin/env python3
# Команда фонарю по USB-UART (без перезагрузки платы):
#   ./led.py N 300     ./led.py W 11     ./led.py TEST     ./led.py "?"
import sys, os, time, termios, select
port = sys.argv[1] if len(sys.argv) > 2 and sys.argv[1].startswith('/dev/') else '/dev/ttyACM0'
args = [a for a in sys.argv[1:] if a != port]
fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[3] = 0                  # raw
a[2] = (a[2] | termios.CLOCAL | termios.CREAD) & ~termios.HUPCL
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
termios.tcflush(fd, termios.TCIFLUSH)
os.write(fd, (' '.join(args) + '\n').encode())
buf, t = b'', time.time()
while time.time() - t < 1.2:
    if select.select([fd], [], [], 0.1)[0]:
        try: buf += os.read(fd, 4096)
        except BlockingIOError: pass
print(buf.decode(errors='replace').rstrip())
os.close(fd)
