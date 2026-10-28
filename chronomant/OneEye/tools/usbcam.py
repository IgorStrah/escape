#!/usr/bin/env python3
"""Живое видео с камеры «не моргай» по USB (без Wi-Fi) — для вклейки/наведения.
    python3 tools/usbcam.py [/dev/ttyACM0]   → открыть http://localhost:8080
Шлёт плате "aim 1" (камера в JPEG, анализ на паузе), по выходу (Ctrl+C) — "aim 0" (игра снова идёт)."""
import sys, time, threading, serial, http.server, socketserver
PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
frame = None
lock = threading.Lock()

def open_port(baud):
    # DTR/RTS не трогаем: на плате камеры через них автосброс — иначе каждое открытие порта её перезагружает
    s = serial.Serial(); s.port = PORT; s.baudrate = baud; s.timeout = 0.5
    s.dtr = False; s.rts = False
    s.open()
    return s

def reader():
    global frame
    s = open_port(115200)
    buf = b''
    got = 0
    while True:
        if time.time() - got > 3:          # кадров нет 3 с — просим наведение ещё раз (плата могла перезагрузиться)
            s.baudrate = 115200; time.sleep(0.05)
            s.write(b'\naim 1\n'); s.flush(); time.sleep(1.5)
            s.baudrate = 2000000; s.reset_input_buffer(); buf = b''
            got = time.time()
            print('прошу наведение (aim 1)', flush=True)
        buf += s.read(65536)
        while True:
            i = buf.find(b'\xA5\x5AJP')
            if i < 0 or len(buf) < i + 8: buf = buf[max(0, len(buf) - 8):] if i < 0 else buf; break
            n = int.from_bytes(buf[i + 4:i + 8], 'little')
            if n > 400000: buf = buf[i + 4:]; continue
            if len(buf) < i + 8 + n: break
            jpg = buf[i + 8:i + 8 + n]; buf = buf[i + 8 + n:]
            if jpg[:2] == b'\xff\xd8':
                with lock: frame = jpg
                got = time.time()

PAGE = """<!doctype html><meta charset=utf-8><title>Kamera</title><body style='margin:0;background:#111;color:#ddd;font-family:sans-serif'>
<div style='padding:8px'>Живое видео по USB. Зелёный крест — центр кадра, жёлтые линии — зона, где должно быть лицо.</div>
<div style='position:relative;max-width:960px'><img src=/stream style='width:100%;display:block'>
<div style='position:absolute;left:50%;top:0;bottom:0;border-left:1px solid #0f0'></div>
<div style='position:absolute;top:50%;left:0;right:0;border-top:1px solid #0f0'></div>
<div style='position:absolute;left:20%;right:20%;top:0;bottom:0;border-left:1px dashed #ff0;border-right:1px dashed #ff0'></div></div>""".encode()

class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.startswith('/stream'):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f'); self.end_headers()
            last = None
            try:
                while True:
                    with lock: f = frame
                    if f is not None and f is not last:
                        self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(f) + f + b'\r\n')
                        last = f
                    time.sleep(0.02)
            except Exception: return
        else:
            self.send_response(200); self.send_header('Content-Type', 'text/html; charset=utf-8'); self.end_headers()
            self.wfile.write(PAGE)

threading.Thread(target=reader, daemon=True).start()
class TS(socketserver.ThreadingMixIn, http.server.HTTPServer): daemon_threads = True
print('открой http://localhost:8080  (Ctrl+C — выход, камера вернётся в игру)')
try:
    TS(('', 8080), H).serve_forever()
except KeyboardInterrupt:
    s = open_port(2000000); s.write(b'\naim 0\n'); s.flush()
