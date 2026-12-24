# pc_serial_multi.py -- exercise the board UART server with N identical tiles.
import sys, time
import numpy as np
sys.path.insert(0, r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\host')
from host_app import SerialBoard, OUT_GRID, OUT_STRIDE

img_i8 = np.array([int(x.strip(), 16) for x in
                   open(r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\mem\img.hex')
                   if x.strip()], dtype=np.uint8).astype(np.int16)
img_i8 = np.where(img_i8 >= 128, img_i8 - 256, img_i8)
img = np.clip(np.round((img_i8.astype(np.float32) + 127.0) * 127.5 / 127.0),
              0, 255).astype(np.uint8).reshape(96, 96)
gold = np.array([int(x.strip(), 16) for x in
                 open(r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\mem\golden.hex')
                 if x.strip()], dtype=np.uint64)

b = SerialBoard('COM4', 921600, timeout=60)
for n in (1, 3):
    tiles = [img] * n
    t0 = time.time()
    preds, t_us = b.infer(tiles)
    dt = (time.time() - t0) * 1e3
    print('n=%-2d wall=%.1f ms board=%d us' % (n, dt, t_us))
    if n == 1:
        p = preds[0].reshape(OUT_GRID * OUT_GRID, 5)
        bad = 0
        for i in range(36):
            packed = int(p[i, 0]) & 0xff | ((int(p[i, 1]) & 0xff) << 8) | \
                     ((int(p[i, 2]) & 0xff) << 16) | ((int(p[i, 3]) & 0xff) << 24) | \
                     ((int(p[i, 4]) & 0xff) << 32)
            if packed != int(gold[i] & np.uint64(0xffffffffff)):
                bad += 1
                if bad <= 3:
                    print('  MISMATCH %d got=%010x ref=%010x' %
                          (i, packed, int(gold[i] & np.uint64(0xffffffffff))))
        print('  first pred', p[0].tolist(), 'gold', hex(int(gold[0])))
        print('MATCH %d/36 bad=%d' % (36 - bad, bad))
b.close()
