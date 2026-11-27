#!/usr/bin/env python3
# Снимки фонаря под командами: ./map_shot.py <папка> "имя=КОМАНДА" ...   (например "c0=MAP COL 0")
import sys, os, time, termios, subprocess, threading
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
cam = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'quiet', '-f', 'v4l2', '-input_format', 'mjpeg',
                        '-video_size', '1280x720', '-framerate', '10', '-i', '/dev/video0',
                        '-c:v', 'copy', '-f', 'mjpeg', '-'], stdout=subprocess.PIPE)
latest = [None, 0]
def reader():
    buf = b''
    while True:
        chunk = cam.stdout.read(65536)
        if not chunk: return
        buf += chunk
        while True:
            s = buf.find(b'\xff\xd8'); e = buf.find(b'\xff\xd9', s + 2)
            if s < 0 or e < 0: break
            latest[0] = buf[s:e + 2]; latest[1] += 1; buf = buf[e + 2:]
threading.Thread(target=reader, daemon=True).start()
fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd); a[0] = a[1] = a[3] = 0
a[2] = (a[2] | termios.CLOCAL | termios.CREAD) & ~termios.HUPCL
termios.tcsetattr(fd, termios.TCSANOW, a)
def drain():
    while True:
        try: os.read(fd, 65536)
        except BlockingIOError: time.sleep(0.01)
        except OSError: return
threading.Thread(target=drain, daemon=True).start()
time.sleep(2)
for arg in sys.argv[2:]:
    name, c = arg.split('=', 1)
    for part in c.split(';'): os.write(fd, (part.strip() + '\n').encode()); time.sleep(0.1)
    n0 = latest[1]
    while latest[1] < n0 + 15: time.sleep(0.02)
    open(os.path.join(out, name + '.jpg'), 'wb').write(latest[0])
cam.terminate()
