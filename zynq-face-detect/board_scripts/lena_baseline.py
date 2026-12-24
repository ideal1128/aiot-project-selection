"""Board vs offline-golden Lena baseline.

Run only after the board server is back at the same baud:
  python lena_baseline.py --port COM4 --baud 3000000
It sends the exact int8 tile bytes saved by sim/offline_lena.py, compares all
36x5 outputs, then prints board/offline boxes at the same threshold.
"""
import argparse
import sys, json
import numpy as np
import serial

sys.path.insert(0, r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\host')
from host_app import (MAGIC, REQ_HDR, RSP_HDR, OUT_BYTES, OUT_WORDS, OUT_STRIDE,
                      make_tiles, decode_one, nms, S_OUT)

SIM = r'E:\ds_workplace\projects\zynq-face-detect\sim'
REF = r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference'

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='COM4')
ap.add_argument('--baud', type=int, default=3000000)
args = ap.parse_args()

q = np.load(SIM + r'\lena_tiles_q.npy').astype(np.int8)
g = np.load(SIM + r'\lena_golden_preds.npy').astype(np.int8)
assert q.shape[0] == g.shape[0]

s = serial.Serial(args.port, args.baud, timeout=60, write_timeout=10)
s.reset_input_buffer()
hdr = REQ_HDR.pack(MAGIC, 1, q.shape[0], 0)
s.write(hdr + q.tobytes())
rh = s.read(RSP_HDR.size)
magic, seq, n, status, t_us = RSP_HDR.unpack(rh)
raw = b''
while len(raw) < n * OUT_BYTES:
    raw += s.read(n * OUT_BYTES - len(raw))
arr = np.frombuffer(raw, dtype=np.int8).reshape(n, OUT_WORDS, OUT_STRIDE)[:, :, :5]
print('magic=%x n=%d status=%d board_us=%d' % (magic, n, status, t_us))

for i in range(n):
    diff = arr[i].astype(np.int32) - g[i].astype(np.int32)
    print(f'tile{i}: mismatch words={np.sum(np.any(diff != 0, axis=1))}/36 '
          f'maxabs={np.abs(diff).max()} maxobj_board={1/(1+np.exp(-float(arr[i,:,0].max())*S_OUT)):.3f} '
          f'maxobj_golden={1/(1+np.exp(-float(g[i,:,0].max())*S_OUT)):.3f}')

img = __import__('cv2').imread(SIM + r'\lena.jpg')
tiles = make_tiles(img, (1.0, 0.62, 0.38))
for tag, preds in (('board', arr), ('golden', g)):
    boxes = []
    for p, (_, info) in zip(preds, tiles):
        boxes += decode_one(p, info, img.shape)
    boxes.sort(key=lambda z: z[4], reverse=True)
    print(tag, 'boxes', len(boxes), 'keep', nms(boxes, 0.2)[:1])

np.save(SIM + r'\lena_board_preds.npy', arr)
print('saved lena_board_preds.npy')
s.close()
