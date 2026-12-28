"""Geometry/configuration regression tests for the one-LiDAR Gazebo overlay."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from park_lift import TRAVEL_POSITION, TRAVEL_MIN, lift_position, is_travel_position, slide_position, LIFT_MAX, SLIDE_EXTENDED, SLIDE_PICK_MAX
from navigation_diagnostics import floor_odom_bounds, floor_margin, scan_stop_zone

XACRO='{http://www.ros.org/wiki/xacro}'


def xyz(element):
    return tuple(float(v) for v in element.get('xyz').split())


class SimulationGeometryTests(unittest.TestCase):
    def setUp(self):
        self.robot=ET.parse(ROOT/'sim/competition_robot.urdf.xacro').getroot()
        self.world=ET.parse(ROOT/'sim/robocon2027_arena.sdf').getroot()
        self.nav=yaml.safe_load((ROOT/'config/nav2_robot1.yaml').read_text())
        self.base_z=xyz(self.robot.find("joint[@name='${p}base_fixed']/origin"))[2]
        self.scan_z=self.base_z+xyz(self.robot.find("joint[@name='${p}laser_fixed']/origin"))[2]

    def test_single_lidar_height_and_360_degree_scan(self):
        sensors=[s for s in self.robot.findall('.//sensor') if s.get('type')=='gpu_lidar']
        self.assertEqual(len(sensors),1)
        sensor=sensors[0]
        self.assertEqual(sensor.attrib['type'],'gpu_lidar')
        self.assertAlmostEqual(self.scan_z,.175)
        self.assertLess(self.scan_z,.20)
        self.assertEqual(sensor.findtext('lidar/scan/horizontal/samples'),'720')
        angles=[float(sensor.findtext(f'lidar/scan/horizontal/{k}')) for k in ('min_angle','max_angle')]
        self.assertAlmostEqual(angles[1]-angles[0],2*math.pi,places=6)
        self.assertIsNone(sensor.find('lidar/scan/vertical'))

    def test_chassis_clearance_wheel_axle_and_mass_inertia(self):
        body=self.robot.find("link[@name='${p}base_link']")
        dims=list(map(float,body.find('visual/geometry/box').get('size').split()))
        self.assertEqual(dims,[.6,.6,.10])
        self.assertEqual(body.find('visual/geometry/box').get('size'),body.find('collision/geometry/box').get('size'))
        self.assertAlmostEqual(self.base_z-dims[2]/2,.05)
        self.assertAlmostEqual(self.base_z+dims[2]/2,.15)
        self.assertAlmostEqual(self.scan_z-(self.base_z+dims[2]/2),.025)
        wheel=self.robot.find(f"{XACRO}macro[@name='wheel']")
        wheel_axle=self.base_z+float(wheel.find('joint/origin').get('xyz').split()[-1])
        self.assertAlmostEqual(wheel_axle,.075)
        radius=float(wheel.find('link/visual/geometry/cylinder').get('radius'))
        self.assertAlmostEqual(wheel_axle-radius,0.)
        self.assertAlmostEqual(self.scan_z-(wheel_axle+radius),.025)
        m=float(body.find('inertial/mass').get('value'))
        i=body.find('inertial/inertia')
        self.assertEqual(m,18.)
        for key,j,k in [('ixx',1,2),('iyy',0,2),('izz',0,1)]:
            self.assertAlmostEqual(float(i.get(key)),m/12*(dims[j]**2+dims[k]**2))

    def test_lift_old_working_coordinates_parked_geometry(self):
        lift=self.robot.find("joint[@name='${p}lift_joint']")
        carriage=self.robot.find("link[@name='${p}lift_carriage']")
        zero=self.base_z+xyz(lift.find('origin'))[2]
        self.assertAlmostEqual(zero,.17)
        self.assertEqual(lift.find('limit').get('lower'),'-0.10')
        self.assertEqual(lift.find('limit').get('upper'),'0.97')
        self.assertLessEqual(zero+LIFT_MAX+.05,1.2)
        h=float(carriage.find('visual/geometry/box').get('size').split()[2])
        # At q=0 the carriage intersects the scan, hence travel-position check.
        self.assertLess(zero-h/2,self.scan_z)
        self.assertGreater(zero+h/2,self.scan_z)
        self.assertGreater(zero+TRAVEL_MIN-h/2,self.scan_z+.025)
        for name in ('left','right'):
            f=self.robot.find(f"joint[@name='${{p}}{name}_finger_joint']")
            finger=self.robot.find(f"link[@name='${{p}}{name}_finger']")
            fh=float(finger.find('visual/geometry/box').get('size').split()[2])
            self.assertGreater(zero+TRAVEL_MIN+xyz(f.find('origin'))[2]-fh/2,self.scan_z+.025)
        self.assertGreater(TRAVEL_POSITION,TRAVEL_MIN)
        init=self.robot.find(".//ros2_control/joint[@name='${p}lift_joint']/state_interface[@name='position']/param[@name='initial_value']")
        self.assertAlmostEqual(float(init.text),TRAVEL_POSITION)

    def test_lift_feedback_guard(self):
        self.assertIsNone(lift_position(None,'robot1'))
        self.assertFalse(is_travel_position(lift_position(NS(name=['robot2/lift_joint'],position=[.12]),'robot1')))
        self.assertFalse(is_travel_position(lift_position(NS(name=['robot1/lift_joint'],position=[0.]),'robot1')))
        self.assertFalse(is_travel_position(lift_position(NS(name=['robot1/lift_joint'],position=[math.nan]),'robot1')))
        self.assertTrue(is_travel_position(lift_position(NS(name=['robot1/lift_joint'],position=[.12]),'robot1')))

    def test_compact_and_deployed_gripper_dimensions(self):
        lift=self.robot.find("joint[@name='${p}lift_joint']")
        slide=self.robot.find("joint[@name='${p}gripper_slide_joint']")
        finger=self.robot.find("joint[@name='${p}left_finger_joint']")
        finger_len=float(self.robot.find("link[@name='${p}left_finger']/visual/geometry/box").get('size').split()[0])
        tip_compact=xyz(lift.find('origin'))[0]+xyz(slide.find('origin'))[0]+xyz(finger.find('origin'))[0]+finger_len/2
        self.assertAlmostEqual(tip_compact+.30,.66)
        self.assertAlmostEqual(tip_compact+SLIDE_EXTENDED+.30,.885)
        self.assertEqual(finger.find('parent').get('link'),'${p}gripper_slide')
        self.assertAlmostEqual(float(slide.find('limit').get('upper')),SLIDE_PICK_MAX)
        self.assertLessEqual(tip_compact+SLIDE_PICK_MAX+.30,1.4)
        for robot in ('robot1','robot2'):
            cfg=yaml.safe_load((ROOT/'config'/f'controllers_{robot}.yaml').read_text())
            self.assertEqual(cfg[f'/{robot}/gripper_slide_controller']['ros__parameters']['joints'],[robot+'/gripper_slide_joint'])

    def test_competition_spawn_boxes_and_mapping_isolation(self):
        layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())
        for robot in ('robot1','robot2'):
            x,y,yaw=layout['competition'][robot+'_spawn']; xmin,xmax,ymin,ymax=layout['competition'][robot+'_zone']
            self.assertAlmostEqual(yaw,math.pi/2)
            self.assertGreater(x-.30,xmin+.01);self.assertLess(x+.30,xmax-.01)
            self.assertGreater(y-.30,ymin+.01);self.assertLess(y+.36,ymax-.01)
        launch=(ROOT/'launch/competition_safe.launch.py').read_text()
        self.assertIn("default_value='competition'",launch)
        self.assertIn("['--inactive'] if competition_setup",launch)
        self.assertIn("'0.0' if competition_setup else '0.225'",launch)
        self.assertIn("'spawn_mode:=mapping'",(ROOT/'autotest.py').read_text())

    def test_robot_description_is_explicitly_typed_as_string(self):
        launch=(ROOT/'launch/competition_safe.launch.py').read_text()
        self.assertIn("'robot_description': ParameterValue(robot_description, value_type=str)",launch)

    def test_match_feedback_checks(self):
        from match_control import compact_ready, stationary
        names=['robot1/lift_joint','robot1/gripper_slide_joint']+[f'robot1/{s}_{e}_wheel_joint' for s in ('left','right') for e in ('front','rear')]
        msg=NS(name=names,position=[.12,0.,0.,0.,0.,0.],velocity=[0.]*6)
        self.assertTrue(compact_ready(msg,'robot1'))
        self.assertTrue(stationary(msg,'robot1'))
        msg.position[1]=.225
        self.assertFalse(compact_ready(msg,'robot1'))
        msg.velocity[3]=1.
        self.assertFalse(stationary(msg,'robot1'))

    def test_original_field_restored_without_extra_walls(self):
        walls=[m for m in self.world.findall('world/model') if m.get('name','').startswith('localization_wall_')]
        self.assertEqual(walls,[])
        field=self.world.find("world/include[name='robocon2027_field']")
        self.assertIsNotNone(field)
        self.assertEqual(field.findtext('uri'),'model://robocon2027_field')
        layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())
        self.assertAlmostEqual(layout['original_rim_height'],.10)
        self.assertLess(layout['original_rim_height'],self.scan_z)

    def test_inflation_tuning_keeps_full_footprint_and_floor_margin(self):
        layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())
        for key in ('local_costmap','global_costmap'):
            c=self.nav[key][key]['ros__parameters']
            footprint=yaml.safe_load(c['footprint'])
            radius=max(math.hypot(abs(x)+c['footprint_padding'],abs(y)+c['footprint_padding']) for x,y in footprint)
            self.assertGreaterEqual(c['inflation_layer']['inflation_radius'],radius)
            self.assertAlmostEqual(c['inflation_layer']['inflation_radius'],.70)
            self.assertAlmostEqual(c['inflation_layer']['cost_scaling_factor'],4.)
            self.assertGreater(layout['floor_abort_margin'],radius)
        self.assertGreater(layout['floor_goal_margin'],layout['floor_abort_margin'])
        bounds=floor_odom_bounds(layout)
        self.assertAlmostEqual(floor_margin(bounds,0.,0.),1.175)
        self.assertLess(floor_margin(bounds,-.5,0.),layout['floor_abort_margin'])
        self.assertLess(floor_margin(bounds,-2.,0.),0.)

    def test_autotest_defers_navigation_until_localization(self):
        launch=(ROOT/'launch/nav_robot1.launch.py').read_text()
        driver=(ROOT/'autotest.py').read_text()
        self.assertIn("LaunchConfiguration('navigation_autostart')",launch)
        self.assertIn("'navigation_autostart:=false'",driver)
        self.assertLess(driver.index('wait_for(amcl_tf_ready'),driver.index('req.command=ManageLifecycleNodes.Request.STARTUP'))
        self.assertIn("'--mapping-only'",driver)

    def test_spawn_clear_of_stop_zone_when_rotating(self):
        layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())
        half=layout['floor_half_extent']
        self.assertAlmostEqual(half,5.525)
        x,y,yaw=layout['robot1_spawn']
        self.assertEqual(yaw,0.)
        stop=yaml.safe_load(self.nav['collision_monitor']['ros__parameters']['PolygonStop']['points'])
        radius=max(math.hypot(a,b) for a,b in stop)
        self.assertGreater(min(half-abs(x),half-abs(y)),radius+.20)
        for actual,expected in zip(floor_odom_bounds(layout),(-half-x,half-x,-half-y,half-y)):
            self.assertAlmostEqual(actual,expected)
        self.assertEqual(layout['robot2_spawn'],[4.5,-5.,0.])
        launch=(ROOT/'launch/competition_safe.launch.py').read_text()
        self.assertIn("'robot1', *spawn1",launch)
        self.assertIn("'robot1_map_x': spawn1[0]",launch)
        self.assertIn("'robot1_map_y': spawn1[1]",launch)

    def test_historical_tall_wall_scan_regression_at_failed_turn(self):
        layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())
        half=layout['floor_half_extent']
        cfg=self.nav['collision_monitor']['ros__parameters']['PolygonStop']
        polygon=yaml.safe_load(cfg['points'])
        def wall_scan(x,y,yaw):
            # Ideal planar scan of the former tall square perimeter, no fake data
            # are published to ROS. This is only an offline geometry test.
            step=2*math.pi/719
            ranges=[]
            for i in range(720):
                a=-math.pi+i*step+yaw
                c,s=math.cos(a),math.sin(a)
                tx=((half if c>0 else -half)-x)/c if abs(c)>1e-9 else math.inf
                ty=((half if s>0 else -half)-y)/s if abs(s)>1e-9 else math.inf
                ranges.append(min(tx,ty))
            return NS(ranges=ranges,angle_min=-math.pi,angle_increment=step,range_min=.1,range_max=12.)
        self.assertFalse(scan_stop_zone(wall_scan(-5,-5,0.),(0.,0.,0.),polygon,2)['blocked'])
        # The former spawn's stop polygon intersects a wall on a small turn.
        self.assertTrue(scan_stop_zone(wall_scan(-5,-5,.14875),(0.,0.,0.),polygon,2)['blocked'])
        for deg in range(0,360,5):
            x,y,_=layout['robot1_spawn']
            self.assertFalse(scan_stop_zone(wall_scan(x,y,math.radians(deg)),(0.,0.,0.),polygon,2)['blocked'])

    def test_stop_zone_diagnostic_filters_invalid_and_transforms_points(self):
        polygon=[(.8,.44),(.8,-.44),(-.47,-.44),(-.47,.44)]
        scan=NS(ranges=[.5,.5,math.nan,math.inf,.01,13.],angle_min=0.,angle_increment=.01,range_min=.1,range_max=12.)
        self.assertTrue(scan_stop_zone(scan,(0.,0.,0.),polygon,2)['blocked'])
        self.assertFalse(scan_stop_zone(scan,(.5,0.,0.),polygon,2)['blocked'])
        self.assertEqual(scan_stop_zone(scan,(0.,0.,0.),polygon,2)['hit_count'],2)
        self.assertFalse(scan_stop_zone(scan,(0.,0.,0.),polygon,3)['blocked'])

    def test_same_scan_for_mapping_localization_and_obstacles(self):
        for key in ('local_costmap','global_costmap'):
            c=self.nav[key][key]['ros__parameters']
            self.assertNotIn('low_obstacle_layer',c['plugins'])
            self.assertEqual(c['obstacle_layer']['observation_sources'],'scan')
            scan=c['obstacle_layer']['scan']
            self.assertEqual(scan['topic'],'/robot1/scan')
            self.assertTrue(scan['marking'])
            self.assertTrue(scan['clearing'])
            self.assertLess(scan['min_obstacle_height'],self.scan_z)
            self.assertGreater(scan['max_obstacle_height'],self.scan_z)
        self.assertEqual(self.nav['amcl']['ros__parameters']['scan_topic'],'/robot1/scan')
        slam=yaml.safe_load((ROOT/'config/slam_robot1.yaml').read_text())
        self.assertEqual(slam['/robot1/slam_toolbox']['ros__parameters']['scan_topic'],'/robot1/scan')

    def test_footprint_and_stop_guard_enclose_extended_fingers(self):
        p=self.nav['local_costmap']['local_costmap']['ros__parameters']
        f=yaml.safe_load(p['footprint'])
        self.assertGreater(max(x for x,y in f),.585)
        self.assertGreater(max(y for x,y in f if x>.60),.245)
        cm=self.nav['collision_monitor']['ros__parameters']
        self.assertEqual(cm['observation_sources'],['scan'])
        self.assertEqual(cm['scan']['topic'],'/robot1/scan')
        stop=yaml.safe_load(cm['PolygonStop']['points'])
        self.assertGreaterEqual(max(x for x,y in stop)-.585,.20)
        self.assertGreater(min(x for x,y in f),min(x for x,y in stop))
        self.assertGreater(max(y for x,y in stop),max(y for x,y in f))

    def test_launch_and_rviz_have_no_removed_sensors(self):
        launch=(ROOT/'launch/competition_safe.launch.py').read_text()
        rviz=(ROOT/'sim/robot1_slam.rviz').read_text()
        self.assertIn("LOCAL_SIM / 'competition_robot.urdf.xacro'",launch)
        self.assertIn("LOCAL_SIM / 'robocon2027_arena.sdf'",launch)
        self.assertIn('park_lift.py',launch)
        self.assertIn('/scan@sensor_msgs/msg/LaserScan',launch)
        self.assertIn('/robot1/scan',rviz)
        for content in (launch,rviz,(ROOT/'autotest.py').read_text(),(ROOT/'check.py').read_text()):
            self.assertNotIn('scan_low_',content)


if __name__=='__main__':
    unittest.main()
