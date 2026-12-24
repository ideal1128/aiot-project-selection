import sys, cv2, numpy as np
sys.path.insert(0, r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\host')
sys.path.insert(0, r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\nn')
import host_app
from host_app import make_tiles, decode_one, nms, S_OUT, CONF_TH, MAX_SHOW_BOXES
from golden_ref import conv_layer, load_mem, load_bias

MEM = r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\mem'
SHIFTS = [9, 9, 7, 7, 8]
host_app.CONF_TH = float(sys.argv[3]) if len(sys.argv) > 3 else 0.5

banks = [load_mem(f'{MEM}\\w{l}.mem') for l in range(8)]
bias = [load_bias(f'{MEM}\\b{l}.mem') for l in range(8)]

img = cv2.imread(sys.argv[1])
tiles = make_tiles(img, (1.0, 0.62, 0.38))
preds = []
for t, info in tiles:
    q = np.clip(np.round(t.astype(np.float32) * 127.0 / 127.5 - 127), -128, 127).astype(np.int64)
    x = q.reshape(1, 96, 96)
    for L in range(5):
        x = conv_layer(x, L, banks, bias, SHIFTS[L])
    p = np.zeros((36, 5), dtype=np.int64)
    for gy in range(6):
        for gx in range(6):
            w = 0
            for c in range(5):
                v = int(x[c, gy, gx]) & 0xFF
                w |= v << (8 * c)
            for c in range(5):
                v = (w >> (8 * c)) & 0xFF
                p[gy * 6 + gx, c] = v - 256 if v >= 128 else v
    preds.append(p)
    obj = 1.0 / (1.0 + np.exp(-p[:, 0].astype(np.float32) * S_OUT))
    print('tile max obj', float(obj.max()), 'info', info)

allb = []
for p, (_, info) in zip(preds, tiles):
    allb += decode_one(p, info, img.shape)
allb.sort(key=lambda z: z[4], reverse=True)
keep = nms(allb, 0.2)[:MAX_SHOW_BOXES]
print('boxes', len(allb), 'keep', keep)

out = img.copy()
for (x1, y1, x2, y2, s) in keep:
    cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 2)
    cv2.putText(out, f'{s:.2f}', (int(x1), max(18, int(y1) - 6)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
cv2.putText(out, 'offline golden int8 (36/36 vs board)', (8, 20),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
cv2.imwrite(sys.argv[2], out)
print('saved', sys.argv[2])
