import sys, cv2, numpy as np
sys.path.insert(0, r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\host')
from host_app import SerialBoard, make_tiles, decode_one, nms, S_OUT
img = cv2.imread(r'E:\ds_workplace\projects\zynq-face-detect\sim\lena.jpg')
tiles = make_tiles(img, (1.0,0.62,0.38))
b = SerialBoard('COM4', 921600)
preds, t = b.infer([t for t,_ in tiles])
print('board_us', t, 'tiles', len(tiles))
allb=[]
for p,(_,info) in zip(preds,tiles):
    objs=1.0/(1.0+np.exp(-p[:,0].astype(np.float32)*S_OUT))
    print('tile max obj', float(objs.max()), 'info', info)
    allb += decode_one(p, info, img.shape)[:1]
allb.sort(key=lambda z:z[4], reverse=True)
print('keep', nms(allb, 0.2)[:1])
b.close()