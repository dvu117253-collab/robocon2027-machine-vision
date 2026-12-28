import cv2,sys
d,out,cam,*ts=sys.argv[1:];c=cv2.VideoCapture(f'{d}/{cam}.mp4');n=int(c.get(7));f=[]
for t in ts:c.set(1,min(n-1,int(float(t)*10)));f.append(cv2.resize(c.read()[1],(640,360)))
while len(f)%3:f.append(f[-1]*0)
cv2.imwrite(out,cv2.vconcat([cv2.hconcat(f[i:i+3]) for i in range(0,len(f),3)]))
