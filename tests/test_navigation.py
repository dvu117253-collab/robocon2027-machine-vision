"""Offline regression tests; no ROS graph or Gazebo required."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from goal_selection import choose_goal
from scan_conditioner import condition_ranges


def grid(data, resolution=.05, origin=(-2.,-2.), yaw=0.):
    h,w = data.shape
    return NS(data=data.ravel().tolist(), info=NS(
        width=w, height=h, resolution=resolution,
        origin=NS(position=NS(x=origin[0],y=origin[1]),
                  orientation=NS(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))))


class ScanConditionerTests(unittest.TestCase):
    def test_mapper_uses_real_wall_returns(self):
        import yaml
        config=yaml.safe_load((ROOT/'config/slam_robot1.yaml').read_text())
        mapper=config['/robot1/slam_toolbox']['ros__parameters']
        self.assertEqual(mapper['max_laser_range'],11.9)
        self.assertEqual(mapper['scan_topic'],'/robot1/scan')
        self.assertNotIn('scan_conditioner.py',(ROOT/'launch/slam_robot1.launch.py').read_text())
        self.assertEqual(mapper['min_pass_through'],0)

    def test_no_return_not_occupied_endpoint(self):
        # Karto traces a measurement exactly at its threshold without a hit.
        vals=condition_ranges([.4,7.9,8.,9.,12.,math.inf],.1,12.,8.)
        self.assertEqual(vals,[.4,7.9,8.,8.,8.,8.])

    def test_invalid_scan_never_converted_to_free(self):
        vals=condition_ranges([math.nan,-math.inf,.03,-1.,13.],.1,12.,8.)
        self.assertTrue(math.isnan(vals[0]))
        self.assertEqual(vals[1:],[-math.inf,.03,-1.,13.])

    def test_range_cap_must_be_inside_valid_range(self):
        with self.assertRaises(ValueError):
            condition_ranges([math.inf],.1,8.,8.)


class GoalSelectionTests(unittest.TestCase):
    def test_open_map_and_floor_bounds(self):
        a=np.zeros((120,120),dtype=np.int16)
        diag={}
        goal=choose_goal(grid(a), (0.,0.), clearance=.58, near=.8, far=2.8,
                         allowed=lambda x,y:(x>.1)&(y>.1),
                         diagnostics=diag)
        self.assertIsNotNone(goal,diag)
        self.assertGreater(goal[0],.1)
        self.assertGreater(goal[1],.1)
        self.assertGreaterEqual(diag['goal_clearance_m'],.58)

    def test_unknown_and_occupied_are_not_safe(self):
        for value in (-1,100):
            with self.subTest(value=value):
                a=np.full((80,80),value,dtype=np.int16)
                a[35:45,35:45]=0
                diag={}
                self.assertIsNone(choose_goal(grid(a),(0.,0.),diagnostics=diag))
                self.assertEqual(diag['reason'],'no_cell_with_required_clearance')

    def test_no_snap_to_safe_region_across_wall(self):
        a=np.full((100,100),-1,dtype=np.int16)
        a[35:45,39:44]=0
        a[:,44]=100
        a[:,45:]=0
        diag={}
        self.assertIsNone(choose_goal(grid(a),(0.,0.),diagnostics=diag))
        self.assertEqual(diag['reason'],'no_safe_cell_in_robot_free_component')

    def test_reject_start_in_occupied_cell(self):
        a=np.zeros((80,80),dtype=np.int16)
        a[40,40]=100
        self.assertIsNone(choose_goal(grid(a), (0.025,.025)))

    def test_short_goal_without_reducing_clearance(self):
        a=np.full((80,80),-1,dtype=np.int16)
        a[26:54,26:64]=0
        g=grid(a)
        self.assertIsNone(choose_goal(g,(0.,0.),near=.8,far=2.,clearance=.62))
        diag={}
        goal=choose_goal(g,(0.,0.),near=.45,far=2.,clearance=.62,diagnostics=diag)
        self.assertIsNotNone(goal,diag)
        self.assertGreaterEqual(diag['goal_clearance_m'],.62)

    def test_rotated_grid(self):
        a=np.zeros((80,80),dtype=np.int16)
        g=grid(a, origin=(2.,-2.),yaw=math.pi/2)
        goal=choose_goal(g,(0.,0.),near=.8,far=1.5)
        self.assertIsNotNone(goal)
        self.assertGreaterEqual(math.hypot(*goal[:2]),.8)

    def test_saved_failure_map(self):
        from PIL import Image
        path=ROOT/'runs/20261226_213917_43750/robot1_map.pgm'
        if not path.exists():
            self.skipTest('Original diagnostic map not present')
        a=np.flipud(np.array(Image.open(path)))
        data=np.where(a==254,0,np.where(a==0,100,-1))
        diag={}
        self.assertIsNone(choose_goal(grid(data,origin=(0.,0.)),(0.,0.),diagnostics=diag))
        self.assertEqual(diag['reason'],'no_cell_with_required_clearance')
        self.assertEqual(diag['safe_cells'],0)
        self.assertAlmostEqual(diag['max_clearance_m'],.436,places=3)


if __name__=='__main__':
    unittest.main()
