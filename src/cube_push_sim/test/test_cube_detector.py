"""Check geometric ranging, flat target rejection, hue wrapping and safe cropping."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
import unittest
import cv2
import numpy as np
from cube_geometry import project_top,detect_cubes,detect_zones,bearing_candidates
from mission import delivered_inside,wrap,Mission,zone_relative_error,push_route,waypoint_push_speed
from evaluate_run import evaluate
K=np.array([160.,0,160.,0,160.,120.,0,0,1.])

def image_of_cube(color,center=(.50,0),angle=.2):
    points=project_top(center,angle,K)
    image=np.zeros((240,320,3),np.uint8)
    cv2.fillConvexPoly(image,np.rint(points).astype(np.int32),color)
    return image

class DetectionTest(unittest.TestCase):
    def test_real_rotated_red_side_fringe_does_not_hide_top(self):
        image=cv2.imread(str(Path(__file__).parent/'fixtures/red_side_fringe.png'))
        detections=detect_cubes(image,K)
        self.assertEqual([d['color'] for d in detections],['red'])
        self.assertAlmostEqual(detections[0]['position_base']['x'],.652,delta=.02)
        self.assertAlmostEqual(detections[0]['position_base']['y'],-.006,delta=.015)
        np.testing.assert_allclose(detections[0]['top_size_m'],(.18,.18),atol=.01)
    def test_waypoint_brakes_with_delayed_camera_and_drive_deceleration(self):
        # 200 ms old feedback and the URDF's 0.5 m/s² acceleration/deceleration.
        # An instant zero command at the waypoint would coast past it.
        x=0.;v=0.;history=[0.]*11;stopped=False;target=1.
        for _ in range(2000):
            remaining=target-history[-11]
            stopped=stopped or remaining<.06
            requested=0. if stopped else waypoint_push_speed(.4,remaining)
            v+=max(-.5*.02,min(.5*.02,requested-v));x+=v*.02;history.append(x)
            if stopped and v<1e-6:break
        self.assertTrue(stopped)
        self.assertGreater(x,target-.08)
        self.assertLess(x,target+.03)
    def test_confirmed_target_remains_reserved_without_camera_observation(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from rclpy.time import Time
        from sensor_msgs_py import point_cloud2
        publisher=Mock()
        fake=SimpleNamespace(delivered=['green'],active='red',mode='nav',observations={},cloud=publisher,
                             world=lambda x,y:(x+2.4,y+1.4),
                             get_clock=lambda:SimpleNamespace(now=lambda:Time()))
        Mission.publish_obstacles(fake)
        msg=publisher.publish.call_args.args[0]
        points=np.array([tuple(p) for p in point_cloud2.read_points(msg,field_names=('x','y','z'))])
        target_points = points[points[:, 0] > 4]
        self.assertEqual(len(target_points), 169)
        np.testing.assert_allclose(target_points[:, :2].min(axis=0), (4.45, 1.1), atol=1e-6)
        np.testing.assert_allclose(target_points[:, :2].max(axis=0), (5.05, 1.7), atol=1e-6)
        self.assertEqual(len(points[points[:, 0] < 1]), 50)
        fake.mode = 'push'
        Mission.publish_obstacles(fake)
        msg = publisher.publish.call_args.args[0]
        points = np.array([tuple(p) for p in point_cloud2.read_points(msg, field_names=('x','y','z'))])
        self.assertEqual(len(points[points[:, 0] < 1]), 25)
    def test_red_push_sweeps_clear_of_delivered_green_and_blue(self):
        # Protect the whole legal target squares, not one lucky cube position.
        route=push_route('red')[1:]+[(2.35,1.2)]
        zones=[(2.05,2.65,-.3,.3),(2.05,2.65,-1.5,-.9)]
        for start,end in zip(route,route[1:]):
            delta=np.array(end)-start;unit=delta/np.linalg.norm(delta)
            side=np.array([-unit[1],unit[0]])
            for t in np.linspace(0,1,101):
                cube=np.array(start)+t*delta
                robot=cube-.4*unit
                corners=np.array([robot+x*unit+y*side for x in [-.2,.36] for y in [-.17,.17]])
                # Include a 3 cm lateral/position allowance around the robot.
                lo=corners.min(axis=0)-.03;hi=corners.max(axis=0)+.03
                for xmin,xmax,ymin,ymax in zones:
                    self.assertTrue(hi[0]<xmin or lo[0]>xmax or hi[1]<ymin or lo[1]>ymax,
                                    f'Red robot sweep enters delivered zone at {cube}')
                    self.assertTrue(cube[0]+.09*np.sqrt(2)+.03<xmin or
                                    cube[0]-.09*np.sqrt(2)-.03>xmax or
                                    cube[1]+.09*np.sqrt(2)+.03<ymin or
                                    cube[1]-.09*np.sqrt(2)-.03>ymax)
    def test_clipped_cube_keeps_bearing_without_invented_position(self):
        im=np.zeros((240,320,3),np.uint8)
        cv2.rectangle(im,(285,85),(319,145),(0,255,0),-1)
        hints=bearing_candidates(im,K)
        self.assertEqual(detect_cubes(im,K),[])
        self.assertEqual(len(hints),1)
        self.assertEqual(hints[0]['color'],'green')
        self.assertLess(hints[0]['bearing_rad'],0)
        self.assertNotIn('position_base',hints[0])
        self.assertNotIn('position_map',hints[0])
    def test_pastel_target_is_not_a_search_hint(self):
        im=np.zeros((240,320,3),np.uint8)
        cv2.rectangle(im,(50,50),(250,200),(191,255,191),-1)
        self.assertEqual(bearing_candidates(im,K),[])
    def test_acquire_follows_edge_hint_and_ignores_map_correction(self):
        from nav_msgs.msg import Odometry
        class Feedback:
            def __init__(self):
                self.step=0;self.commands=[];self.odom=Odometry();self.odom.pose.pose.orientation.w=1.
                self.observations={'green':{'data':{'position_map':{'x':1.,'y':1.}},'stamp':0.,'wall':__import__('time').monotonic()}}
                self.visual_observations=self.observations
                self.candidates={'green':{'data':{'bearing_rad':-.6},'wall':__import__('time').monotonic(),'stamp':0.}}
            def get_logger(self):
                from unittest.mock import Mock
                return Mock()
            def event(self,*a,**k):pass
            def set_mode(self,*a):pass
            def command(self,v=0.,w=0.):self.commands.append((v,w))
            def pose(self):return 0.,0.,0.
            def simtime(self):return self.step*.1
            def spin(self,*a):
                self.step+=1
                if self.step>20:raise AssertionError('Camera acquisition did not converge')
            def visual_cube(self,color):return self.cube(color)
            def cube(self,color):
                if self.step<3:return None
                self.observations[color]['stamp']=self.step*.1
                return self.step*.2,0.,{'bearing_rad':0.,'position_base':{'x':.5,'y':0.}}
        f=Feedback();result=Mission.acquire(f,'green')
        self.assertLess(next(w for v,w in f.commands if w),0.)
        self.assertEqual(f.commands[-1],(0.,0.))
        self.assertEqual(result[2]['position_base']['x'],.5)
    def test_delivery_does_not_require_exact_target_center(self):
        pair={'cube':{'position_base':{'x':.52,'y':.06}},
              'zone':{'position_base':{'x':.6,'y':0.},'yaw_base':0.}}
        relative=zone_relative_error(pair)
        self.assertGreater(np.linalg.norm(relative),.04)
        self.assertTrue(delivered_inside(relative,(0.,0.),margin=.06))
        # A cube can protrude even if its center is within the zone boundary.
        pair['cube']['position_base']['x']=.83
        self.assertFalse(delivered_inside(zone_relative_error(pair),(0.,0.),margin=.06))
    def test_zone_relative_error_respects_target_axes(self):
        pair={'cube':{'position_base':{'x':.52,'y':.06}},
              'zone':{'position_base':{'x':.6,'y':0.},'yaw_base':np.pi/2}}
        np.testing.assert_allclose(zone_relative_error(pair),(.06,.08),atol=1e-6)
    def test_three_colors_with_metric_fit(self):
        for name,color in [('red',(0,0,255)),('green',(0,255,0)),('blue',(255,0,0))]:
            detections=detect_cubes(image_of_cube(color),K)
            self.assertEqual([d['color'] for d in detections],[name])
            self.assertAlmostEqual(detections[0]['position_base']['x'],.5,delta=.04)
    def test_zone_center_survives_near_edge_occlusion_and_side_clipping(self):
        image=np.zeros((240,320,3),np.uint8)
        points=project_top((.45,-.15),.9,K,plane_height=.002,size=.6)
        cv2.fillConvexPoly(image,np.rint(points).astype(np.int32),(255,191,191))
        cv2.rectangle(image,(0,175),(319,239),(0,0,0),-1)
        zones=detect_zones(image,K,-.9)
        self.assertEqual(len(zones),1)
        self.assertAlmostEqual(zones[0]['position_base']['x'],.45,delta=.015)
        self.assertAlmostEqual(zones[0]['position_base']['y'],-.15,delta=.015)
    def test_real_occluded_zone_rejects_cube_antialias_fringe(self):
        image=cv2.imread(str(Path(__file__).parent/'fixtures/zone_occluded.png'))
        zones=detect_zones(image,K,-.9037394259000339,camera_pitch=1.1)
        self.assertEqual(len(zones),1)
        self.assertAlmostEqual(zones[0]['position_base']['x'],.5916641465,delta=.015)
        self.assertAlmostEqual(zones[0]['position_base']['y'],-.0050947020,delta=.015)
    def test_zone_far_edge_clipping_is_rejected(self):
        image=np.zeros((240,320,3),np.uint8)
        cv2.rectangle(image,(30,0),(280,130),(255,191,191),-1)
        self.assertEqual(detect_zones(image,K,-.9),[])
    def test_clipped_cube_is_not_ranged(self):
        im=np.zeros((240,320,3),np.uint8);cv2.rectangle(im,(0,100),(80,200),(255,0,0),-1)
        self.assertEqual(detect_cubes(im,K),[])
    def test_flat_zone_rejected(self):
        im=np.zeros((240,320,3),np.uint8);cv2.rectangle(im,(60,160),(260,170),(0,0,255),-1)
        self.assertEqual(detect_cubes(im,K),[])
    def test_red_hue_wrap(self):
        im=image_of_cube((0,0,255));hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV);hsv[hsv[:,:,1]>0]=(178,255,255)
        self.assertEqual(detect_cubes(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),K)[0]['color'],'red')
    def test_full_containment_includes_rotation_margin(self):
        self.assertTrue(delivered_inside((2.35,1.2),(2.35,1.2)))
        self.assertFalse(delivered_inside((2.55,1.2),(2.35,1.2)))
    def test_independent_oracle_checks_all_corners(self):
        poses=[]
        for color,y in [('red',1.2),('green',0.),('blue',-1.2)]:
            poses.append({'name':color+'_cube','position':{'x':2.35,'y':y,'z':.09},'orientation':{'w':1.}})
        self.assertEqual(evaluate({'pose':poses})['delivered_count'],3)
        poses[0]['position']['x']=2.60
        self.assertEqual(evaluate({'pose':poses})['delivered_count'],2)
    def test_angle_wrap(self):self.assertAlmostEqual(wrap(2*np.pi+.2),.2)

if __name__=='__main__':unittest.main()
