"""Official field geometry (world frame, metres), Rulebook/Appendix V1.1, red side."""
E=.35;S=.20                                   # Earth and Sky Block edges
L1=.60
TRANSFER=(-4.,-3.,-1.8,-.8)                    # x0,x1,y0,y1
STORAGE=(-5.5,-3.5,4.5,5.5)
SHARED=(-.6,.6,-4.85,-3.65)
RAMP_FOOT_Y,RAMP_TOP_Y=2.7,-.8
BR_START=(-4.33,-5.1698,1.5707963)
TR_START=(-5.14,-5.1698,1.5707963)
import os
# Debug only: MATCH_TR='x,y,yaw' / MATCH_BR=... start a robot elsewhere to test one phase.
for _k in('TR','BR'):
    if os.environ.get('MATCH_'+_k):globals()[_k+'_START']=tuple(float(v) for v in os.environ['MATCH_'+_k].split(','))
if os.environ.get('MATCH_SKY5'):SKY5=tuple(float(v) for v in os.environ['MATCH_SKY5'].split(','))   # debug: Sky Block 5 starts here
else:SKY5=None
def level_z(p):return L1 if -3<p[0]<3 and -3<p[1]<3 or p[0]>-4 and -1.8<p[1]<-.8 and p[0]<4 else 0.
def floor_z(p):
    '''Height of the floor under a point: ground, ramp slope or Level 1 (red half and shared parts).'''
    if -4<p[0]<-3 and RAMP_TOP_Y<=p[1]<=RAMP_FOOT_Y:return L1*(RAMP_FOOT_Y-p[1])/(RAMP_FOOT_Y-RAMP_TOP_Y)
    return level_z(p)
SPOTS={'L1 corner SW':(-2.97,-2.47,-2.97,-2.47),'L1 shared S':(-.25,.25,-2.97,-2.47),
       'L1 corner NW':(-2.97,-2.47,2.47,2.97),'L1 shared N':(-.25,.25,2.47,2.97)}
# Ten columns of two. The first front columns get finger room; the rest are packed.
FRONT_X=(-3.68,-4.14,-4.60,-4.96,-5.32);BACK_X=(-3.68,-4.05,-4.42,-4.79,-5.16)
COLUMNS=[(x,4.70) for x in FRONT_X]+[(x,5.25) for x in BACK_X]
# Fig. 4: every Sky Block starts with its red and blue halves SIDE BY SIDE, so neither
# colour faces up. Value is the compass direction of the red half; rows north to south.
SKY=[((c-2)*.2,-4.25+(2-r)*.2,side) for r,c,side in (
    (0,0,'N'),(0,2,'W'),(0,4,'S'),(1,1,'E'),(1,3,'E'),(2,0,'S'),(2,4,'N'),
    (3,1,'W'),(3,3,'W'),(4,0,'N'),(4,2,'E'),(4,4,'S'))]
if SKY5:SKY[5]=(*SKY5,os.environ.get('MATCH_SKY5_RED',SKY[5][2]))
RED_YAW={'E':0.,'N':1.5707963,'W':3.1415927,'S':-1.5707963}  # block +x points to its red half
