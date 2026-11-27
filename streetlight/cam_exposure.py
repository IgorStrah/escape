#!/usr/bin/env python3
# Ручная экспозиция веб-камеры (UVC) без v4l2-ctl:  ./cam_exposure.py 20   (единицы 100 мкс)  |  ./cam_exposure.py auto
import sys, fcntl, struct
VIDIOC_S_CTRL = 0xC008561C
EXPOSURE_AUTO, EXPOSURE_ABS, GAIN = 0x009A0901, 0x009A0902, 0x00980913
fd = open('/dev/video0', 'rb', buffering=0)
def setc(cid, v):
    try: fcntl.ioctl(fd, VIDIOC_S_CTRL, struct.pack('Ii', cid, v)); return 'ok'
    except OSError as e: return str(e)
if sys.argv[1] == 'auto':
    print('auto', setc(EXPOSURE_AUTO, 3), setc(EXPOSURE_AUTO, 0))
else:
    print('manual', setc(EXPOSURE_AUTO, 1), 'exp', setc(EXPOSURE_ABS, int(sys.argv[1])), 'gain', setc(GAIN, 0))
