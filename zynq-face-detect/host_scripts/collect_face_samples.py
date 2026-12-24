"""Capture face samples through the real board pipeline.

Run after the board server is at 3 M:
  python collect_face_samples.py --n 30 --conf 0.5

Saves raw frames, annotated frames and a JSONL record (boxes, score, board_us)
under sim/samples/<timestamp>/.
"""
import argparse
import json
import os
import time

import cv2
import numpy as np

HOST_REF = r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\host'
import sys
sys.path.insert(0, HOST_REF)
from host_app import (SerialBoard, make_tiles, decode_one, nms, S_OUT)  # noqa: E402

OUT_ROOT = r'E:\ds_workplace\projects\zynq-face-detect\sim\samples'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='COM4')
    ap.add_argument('--baud', type=int, default=3000000)
    ap.add_argument('--cam', type=int, default=0)
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--nms', type=float, default=0.2)
    ap.add_argument('--every', type=int, default=1, help='save every N frames')
    args = ap.parse_args()

    stamp = time.strftime('%Y%m%d-%H%M%S')
    outdir = os.path.join(OUT_ROOT, stamp)
    os.makedirs(outdir, exist_ok=True)
    board = SerialBoard(args.port, args.baud)
    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    time.sleep(0.6)

    rows = []
    saved = 0
    t_start = time.time()
    for i in range(args.n):
        ok, frame = cap.read()
        if not ok:
            print('NOFRAME', i)
            break
        tiles = make_tiles(frame)
        preds, board_us = board.infer([t for t, _ in tiles])
        boxes = []
        for p, (_, info) in zip(preds, tiles):
            boxes += decode_one(p, info, frame.shape)
        boxes.sort(key=lambda z: z[4], reverse=True)
        keep = nms(boxes, args.nms)
        row = {
            'i': i,
            'board_us': int(board_us),
            'tiles': len(tiles),
            'boxes': [[round(float(x), 2) for x in b[:4]] + [round(float(b[4]), 3)]
                      for b in keep],
            'max_score': round(float(keep[0][4]), 3) if keep else 0.0,
            'detected': bool(keep and keep[0][4] >= args.conf),
        }
        rows.append(row)
        annotated = frame.copy()
        for (x1, y1, x2, y2, sc) in keep:
            cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)),
                          (0, 0, 255), 2)
            cv2.putText(annotated, f'{sc:.2f}', (int(x1), max(12, int(y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        if i % args.every == 0:
            cv2.imwrite(os.path.join(outdir, f'raw_{i:04d}.png'), frame)
            cv2.imwrite(os.path.join(outdir, f'box_{i:04d}.png'), annotated)
            saved += 1
        print('i=%02d board_ms=%.1f max=%.3f nbox=%d'
              % (i, board_us / 1000.0, row['max_score'], len(keep)))

    with open(os.path.join(outdir, 'records.jsonl'), 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    elapsed = time.time() - t_start
    fps = len(rows) / elapsed if elapsed else 0
    hit = sum(r['detected'] for r in rows)
    print('OUT=%s saved=%d frames=%d detected=%d fps=%.2f'
          % (outdir, saved, len(rows), hit, fps))
    cap.release()
    board.close()


if __name__ == '__main__':
    main()
