
import os
import re
import cv2

real = os.path.realpath('/dev/video/pir_camera')   # e.g. /dev/video0
m = re.fullmatch(r'/dev/video(\d+)', real)
if not m:
    raise RuntimeError(f'Unexpected camera path: {real}')

idx = int(m.group(1))
cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
print(real, idx, cap.isOpened())
