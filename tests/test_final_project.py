"""Offline evidence for the final project's math, perception and reference geometry.
These tests deliberately do not pretend to be ROS/Gazebo physics or mission tests.
"""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from vision_core import detect_blocks,block_center_from_surface
from vision_node import quat_rotate
from reference_map import read_stl,build_map,sections
from odom_icr import lateral_velocity
from final_project import standoff_pose,world_point,in_bounds,pickup_slide,angle_error


class FinalProjectTests(unittest.TestCase):
    def test_rgbd_projection_two_colors(self):
        im=np.zeros((480,640,3),np.uint8);d=np.full((480,640),np.nan,np.float32)
        im[200:280,280:360]=(0,0,255);d[200:280,280:360]=1.
        im[170:220,420:470]=(255,0,0);d[170:220,420:470]=1.5
        k=[400,0,320,0,400,240,0,0,1]
        found=detect_blocks(im,d,k);self.assertEqual([a.color for a in found],['red','blue'])
        self.assertAlmostEqual(found[0].surface_xyz[2],1.)
        self.assertLess(abs(found[0].surface_xyz[0]),.003)
        self.assertAlmostEqual(found[1].surface_xyz[0],(444.5-320)*1.5/400,places=5)

    def test_invalid_depth_and_floor_like_region_rejected(self):
        im=np.zeros((100,100,3),np.uint8);im[10:90,10:90]=(0,0,255)
        depth=np.full((100,100),np.inf,np.float32);k=[100,0,50,0,100,50,0,0,1]
        self.assertEqual(detect_blocks(im,depth,k),[])
        depth[:]=2.;self.assertEqual(detect_blocks(im,depth,k),[]) # much too large
        with self.assertRaises(ValueError):detect_blocks(im,depth[:50],k)
        with self.assertRaises(ValueError):detect_blocks(im,depth,[0,0,50,0,100,50,0,0,1])

    def test_same_colour_objects_split_by_depth(self):
        # Regression, run 20261227_083501: the red lift carriage merged with the red block.
        im=np.zeros((480,640,3),np.uint8);d=np.full((480,640),3.,np.float32)
        im[230:300,280:350]=(0,0,255);d[230:300,280:350]=1.
        im[300:380,150:500]=(0,0,255);d[300:380,150:500]=.42
        found=detect_blocks(im,d,[380,0,320,0,380,240,0,0,1])
        self.assertTrue(any(abs(f.surface_xyz[2]-1.)<.01 and abs(f.uv[0]-314.5)<2 for f in found))
        self.assertFalse(any(f.bbox[2]>200 and f.bbox[3]>100 for f in found))

    def test_optical_rotation_and_surface_center(self):
        q=NS(x=0.,y=0.,z=math.sin(math.pi/4),w=math.cos(math.pi/4))
        np.testing.assert_allclose(quat_rotate(q,(1.,0.,0.)),(0.,1.,0.),atol=1e-8)
        self.assertAlmostEqual(block_center_from_surface((.85,0.,.1))[0],.95)

    def test_navigation_pose_math_and_reach(self):
        self.assertEqual(world_point((0.,0.,0.),(1.,2.)),(1.,2.))
        np.testing.assert_allclose(world_point((3.,4.,math.pi/2),(1.,0.)),(3.,5.),atol=1e-8)
        g=standoff_pose((-3.15,-4.25),(-4.2,-4.25),.95)
        np.testing.assert_allclose(g,(-4.10,-4.25,0.),atol=1e-8)
        self.assertAlmostEqual(pickup_slide(.95),.665)
        with self.assertRaises(ValueError):pickup_slide(1.10)
        self.assertAlmostEqual(angle_error(-math.pi+.05,math.pi-.05),.10)
        cfg=yaml.safe_load((ROOT/'config/mission_training.yaml').read_text())
        self.assertTrue(in_bounds(g,cfg['nav_bounds']))
        self.assertFalse(in_bounds((0.,-4.25),cfg['nav_bounds']))
        self.assertTrue(in_bounds(cfg['drop_base_pose'],cfg['nav_bounds']))

    def test_plane_intersections_ignore_low_rim(self):
        triangles=np.array([[[0.,0.,0.],[1.,0.,.1],[0.,1.,.1]],[[0.,0.,0.],[1.,0.,.4],[0.,1.,.4]]])
        self.assertEqual(len(list(sections(triangles,.175))),1)

    def test_actual_field_reference_and_training_corridor(self):
        mesh=Path.home()/'robocon2027_competition_ws/src/robocon2027_competition_simulator/models/robocon2027_field/meshes/Robocon2027.stl'
        if not mesh.exists():self.skipTest('original arena mesh not present')
        im,stats=build_map(read_stl(mesh));self.assertEqual(im.shape,(221,221));self.assertGreater(stats['segments'],100)
        cfg=yaml.safe_load((ROOT/'config/mission_training.yaml').read_text())
        for xy in (cfg['red_block_spawn'],cfg['blue_decoy_spawn'],cfg['drop_base_pose'],cfg['drop_pad']):
            c=int((xy[0]+5.525)/.05);r=int((xy[1]+5.525)/.05);self.assertEqual(im[220-r,c],254)
        c=int((-3.+5.525)/.05);r=int((-1.2+5.525)/.05);self.assertEqual(im[220-r,c],205) # raised L1 interior: untraversable, no lidar surface

    def test_map_exposes_surfaces_not_interiors(self):
        # Two triangles per wall of a closed 2 m box crossing the lidar plane.
        c=[(-1,-1),(1,-1),(1,1),(-1,1)];tri=[]
        for (ax,ay),(bx,by) in zip(c,c[1:]+c[:1]):tri+=[[(ax,ay,0),(bx,by,0),(bx,by,1)],[(ax,ay,0),(bx,by,1),(ax,ay,1)]]
        im,stats=build_map(np.array(tri,float));self.assertEqual(im[110,110],205)
        self.assertGreater(stats['occupied_cells'],100);self.assertGreater(stats['interior_unknown_cells'],stats['occupied_cells'])

    def test_turning_centre_correction_sign(self):
        self.assertAlmostEqual(lateral_velocity(1.),-.14);self.assertEqual(lateral_velocity(0.),0.)

    def test_isolated_slam_and_velocity_pipeline(self):
        s=(ROOT/'launch/slam_eval.launch.py').read_text();p=(ROOT/'final_project.py').read_text();nav=yaml.safe_load((ROOT/'config/nav2_robot1.yaml').read_text())
        self.assertIn("('/tf', 'slam_eval_tf')",s)
        self.assertIn('robot1/slam_eval_map',(ROOT/'config/slam_eval.yaml').read_text())
        self.assertIn("NS+'/cmd_vel_nav'",p)
        self.assertNotIn("NS+'/diff_drive_controller/cmd_vel'",p)
        self.assertTrue(nav['collision_monitor']['ros__parameters']['PolygonStop']['enabled'])
        self.assertIn('delivery_verified',p);self.assertIn('pickup_verified',p)

if __name__=='__main__':unittest.main()
