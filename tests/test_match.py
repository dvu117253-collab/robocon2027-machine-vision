import math,sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'match'))
import field as F
from referee import Referee

I=np.eye(3)
RED_UP=np.array([[0,0,-1],[0,1,0],[1,0,0.]])           # block +x (red half) points up
E,S,L=F.E,F.S,F.L1
SW=(-2.72,-2.72)

def run(R,B,held=(),n=5,t=1.):
    for i in range(n):R.update(t+i*.1,{k:(np.array(p,float),M) for k,(p,M) in B.items()},set(held))
    return R.result({k:(np.array(p,float),M) for k,(p,M) in B.items()},set(held))

def tower(x,y,sky=RED_UP):
    return {'earth_a':((x,y,L+E/2),I),'earth_b':((x,y,L+1.5*E),I),'sky_a':((x,y,L+2*E+S/2),sky)}

class Scoring(unittest.TestCase):
    def test_transfer_counts_once_when_released_inside(self):
        R=Referee();B={'earth_a':((-3.5,-1.3,L+E/2),I)}
        self.assertEqual(run(R,B,held=['earth_a'])['transfer_points'],0)
        self.assertEqual(run(R,B)['transfer_points'],5)
        self.assertEqual(run(R,B)['transfer_points'],5)
    def test_transfer_needs_whole_block_inside(self):
        self.assertEqual(run(Referee(),{'earth_a':((-3.5,-.9,L+E/2),I)})['transfer_points'],0)
    def test_full_tower_is_70(self):
        T=run(Referee(),tower(*SW));self.assertEqual(T['tower_points'],70);self.assertEqual(T['violations'],{})
    def test_sky_on_its_side_scores_nothing(self):
        self.assertEqual(run(Referee(),tower(*SW,sky=I))['tower_points'],30)
    def test_block_still_gripped_does_not_score(self):
        self.assertEqual(run(Referee(),tower(*SW),held=['sky_a'])['tower_points'],30)
    def test_base_outside_spot_scores_nothing(self):
        self.assertEqual(run(Referee(),tower(-2.3,-2.72))['tower_points'],0)

class Violations(unittest.TestCase):
    def bad(self,n,p):return n in run(Referee(),{n:(p,I)})['violations']
    def test_lifted_over_storage_passing_level1_height_is_fine(self):
        for z in np.arange(.5,.9,.02):self.assertFalse(self.bad('earth_a',(-3.68,4.7,z)))
    def test_earth_on_ground_outside_storage(self):
        self.assertTrue(self.bad('earth_a',(-3.68,3.5,E/2)));self.assertFalse(self.bad('earth_a',(-3.68,4.7,E/2)))
    def test_ramp_dragged_versus_carried(self):
        z=F.floor_z((-3.5,1.));self.assertTrue(0<z<L)
        self.assertTrue(self.bad('earth_a',(-3.5,1.,z+E/2)));self.assertFalse(self.bad('earth_a',(-3.5,1.,z+E/2+.145)))
    def test_level1_floor(self):
        self.assertTrue(self.bad('earth_a',(-2.,-1.4,L+E/2)));self.assertFalse(self.bad('earth_a',(*SW,L+E/2)))
        self.assertTrue(self.bad('sky_a',(-2.,-1.4,L+S/2)))
    def test_sky_on_ground(self):
        self.assertTrue(self.bad('sky_a',(-4.,0.,S/2)))

class LidarBlock(unittest.TestCase):
    def test_skewed_robot_measures_without_bias(self):
        try:from robot_core import Robot
        except ImportError:self.skipTest('needs ROS 2')
        for skew in(-.4,0.,.4):
            r=Robot.__new__(Robot);r.p=np.array([-3.7,3.7,math.pi/2+skew]);xs=np.linspace(-3.68-E/2,-3.68+E/2,40)
            d=np.c_[xs-r.p[0],np.full(40,4.7-E/2)-r.p[1]];c,s=math.cos(r.p[2]),math.sin(r.p[2]);r.scan=d@np.array([[c,-s],[s,c]])
            x,y=r.locate((-3.66,4.72),E,axis=math.pi/2);w=(r.p[0]+c*x-s*y,r.p[1]+s*x+c*y)
            self.assertLess(math.dist(w,(-3.68,4.7)),.01)
    def test_pushed_block_standing_skewed(self):
        try:from robot_core import Robot
        except ImportError:self.skipTest('needs ROS 2')
        for size in(E,S):
            for skew in(-.3,-.1,.2):
                h=size/2;c,s=math.cos(skew),math.sin(skew);R=np.array([[c,-s],[s,c]]);k=np.linspace(-h,h,25)
                side=np.c_[k,np.full(25,h*(-1 if skew<0 else 1))] if skew else np.zeros((0,2))
                r=Robot.__new__(Robot);r.p=np.zeros(3);r.scan=np.r_[np.c_[np.full(25,-h),k],side]@R.T+[.9,.03]
                self.assertLess(math.dist(r.locate((.88,0.),size,axis=0.),(.9,.03)),.015,(size,skew))

if __name__=='__main__':unittest.main()
