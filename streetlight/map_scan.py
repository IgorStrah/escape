#!/usr/bin/env python3
# Покадровая съёмка: каждый светодиод по одному. ./map_scan.py <папка> [V] [N | от-до,от-до]
# Камера /dev/video0 читается потоком MJPEG (берётся последний целый кадр), фонарь — MAP-команды по UART.
import sys, os, time, termios, subprocess, threading
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
V = int(sys.argv[2]) if len(sys.argv) > 2 else 4
arg = sys.argv[3] if len(sys.argv) > 3 else '320'
if '-' in arg:
    idx = [i for part in arg.split(',') for i in range(int(part.split('-')[0]), int(part.split('-')[1]) + 1)]
else:
    idx = list(range(int(arg)))
cam = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'v4l2', '-input_format', 'mjpeg',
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
            latest[0] = buf[s:e + 2]; latest[1] += 1
            buf = buf[e + 2:]
threading.Thread(target=reader, daemon=True).start()
def grab(name, skip=3):                 # пропустить skip кадров после смены шаблона
    n0 = latest[1]
    while latest[1] < n0 + skip: time.sleep(0.02)
    open(os.path.join(out, name + '.jpg'), 'wb').write(latest[0])
fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd); a[0] = a[1] = a[3] = 0
a[2] = (a[2] | termios.CLOCAL | termios.CREAD) & ~termios.HUPCL
termios.tcsetattr(fd, termios.TCSANOW, a)
def drain():                            # читать ответы платы всё время, иначе она встаёт на выводе в порт
    while True:
        try: os.read(fd, 65536)
        except BlockingIOError: time.sleep(0.01)
        except OSError: return
threading.Thread(target=drain, daemon=True).start()
def cmd(c):
    os.write(fd, (c + '\n').encode())
time.sleep(2)
cmd(f'MAP V {V}'); cmd('MAP PIX 9999'); grab('off', 40)   # 4 с — камера успокаивает экспозицию
for i in idx:
    cmd(f'MAP PIX {i}'); grab(f'p{i:03d}')
cmd('MAP PIX 9999'); grab('off2', 5)
cmd('MAP OFF')
cam.terminate()
print('готово')
