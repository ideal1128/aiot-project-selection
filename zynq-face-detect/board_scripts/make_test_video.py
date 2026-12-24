import numpy as np, cv2, os
p=r'E:\ds_workplace\projects\zynq-face-detect\ref\lab7_reference\mem\img.hex'
v=np.array([int(x.strip(),16) for x in open(p) if x.strip()],dtype=np.uint8).astype(np.int16)
v=np.where(v>=128,v-256,v).astype(np.uint8).reshape(96,96)
cv2.imwrite(r'E:\ds_workplace\projects\zynq-face-detect\sim\img.png',cv2.resize(v,(288,288),interpolation=cv2.INTER_NEAREST))
# 640x480 frame: gray background + face centered, moving slowly
canvas=np.full((480,640,3),128,np.uint8)
face=cv2.cvtColor(cv2.resize(v,(240,240),interpolation=cv2.INTER_LINEAR),cv2.COLOR_GRAY2BGR)
out=r'E:\ds_workplace\projects\zynq-face-detect\sim\test_face.mp4'
vw=cv2.VideoWriter(out,cv2.VideoWriter_fourcc(*'mp4v'),10,(640,480))
for i in range(30):
    canvas[:]=128
    x=200+int(40*np.sin(i/5.0)); y=120
    canvas[y:y+240,x:x+240]=face
    vw.write(canvas)
vw.release()
print(out, os.path.getsize(out))
