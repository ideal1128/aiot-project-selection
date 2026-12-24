import cv2, numpy as np, os
im=cv2.imread(r'E:\ds_workplace\projects\zynq-face-detect\sim\lena.jpg')
H,W=480,640
canvas=np.full((H,W,3),128,np.uint8)
face=cv2.resize(im,(400,400))
canvas[40:440,120:520]=face
out=r'E:\ds_workplace\projects\zynq-face-detect\sim\lena.mp4'
vw=cv2.VideoWriter(out,cv2.VideoWriter_fourcc(*'mp4v'),10,(W,H))
for i in range(30): vw.write(canvas)
vw.release(); print(out, os.path.getsize(out))