#!/usr/bin/env python3
"""Camera-feedback cube delivery with Nav2 positioning and exclusive velocity control.

No simulator pose topics/services are used. Arena waypoints are public fixed layout.
"""
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformException


def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def yaw_of(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def clamp(x,a,b):return max(a,min(b,x))
def waypoint_push_speed(requested,remaining):
    # Brake before a waypoint: at 0.4 m/s the 0.5 m/s² drive deceleration
    # alone needs 16 cm, plus camera/control latency. Keep a slow final crawl.
    return min(requested,max(.06,math.sqrt(.6*max(0.,remaining-.10))))
def delivered_inside(center,target,margin=.025):
    # Half diagonal bounds a rotated 18 cm cube for any orientation.
    limit=.30-.09*math.sqrt(2)-margin
    return abs(center[0]-target[0])<=limit and abs(center[1]-target[1])<=limit

def zone_relative_error(pair):
    c=pair['cube']['position_base'];z=pair['zone']['position_base'];theta=pair['zone']['yaw_base']
    dx,dy=c['x']-z['x'],c['y']-z['y']
    return (math.cos(theta)*dx+math.sin(theta)*dy,-math.sin(theta)*dx+math.cos(theta)*dy)

def stable_cube_observations(observations,span=.05):
    if len(observations)<3:return False
    points=[c[2]['position_base'] for c in observations[-3:]]
    return all(max(p[axis] for p in points)-min(p[axis] for p in points)<span for axis in ('x','y'))

def push_route(color):
    # Finish the first turn before the narrow western opening. Cross the
    # eastern opening at its center before turning toward a delivery target.
    through_east = [(.42, -.38), (1.35, -.40)]
    if color == 'red':
        return [(-1.30, 1.075), (-.92, -.05), (-.18, -.02), *through_east, (1.62, -.35), (1.66, .74)]
    if color == 'blue':
        return [(-1.30, -1.075), (-.92, .08), (-.18, .02), *through_east, (1.78, -.58)]
    if color == 'green':
        return [(1.8, -.55)]
    raise ValueError(f'Unknown cube color: {color}')


CUBE_ROWS = {'red': 1.2, 'green': 0., 'blue': -1.2}


def pickup_pose(color):
    y = CUBE_ROWS[color]
    x = -1.6
    if color != 'green':
        # End navigation in the west aisle. Leave enough clearance for the
        # bumper to sweep through the final turn while the cube is stationary.
        stage_x = -2.25
        stage_y = math.copysign(1.47, y)
        return stage_x, stage_y, math.atan2(y - stage_y, x - stage_x)
    waypoint = push_route(color)[0]
    yaw = math.atan2(waypoint[1] - y, waypoint[0] - x)
    standoff = .56
    return x - standoff * math.cos(yaw), y - standoff * math.sin(yaw), yaw


def rounded_push_path(start, waypoints):
    points = [start, *waypoints]
    path = [start]

    def line_to(point):
        x, y = path[-1]
        steps = max(1, math.ceil(math.hypot(point[0] - x, point[1] - y) / .04))
        for i in range(1, steps + 1):
            path.append((x + (point[0] - x) * i / steps, y + (point[1] - y) * i / steps))

    for previous, corner, following in zip(points, points[1:], points[2:]):
        def trim(end):
            dx, dy = end[0] - corner[0], end[1] - corner[1]
            distance = math.hypot(dx, dy)
            fraction = min(.45, .54 / max(distance, .001))
            return corner[0] + dx * fraction, corner[1] + dy * fraction

        before, after = trim(previous), trim(following)
        line_to(before)
        for i in range(1, 25):
            t = i / 24
            path.append(tuple((1-t)**2 * a + 2*t*(1-t)*b + t*t*c
                              for a, b, c in zip(before, corner, after)))
    line_to(points[-1])
    return path


class MissionFailure(RuntimeError):pass

class Mission(Node):
    def __init__(self):
        super().__init__('cube_mission')
        for k,v in [('autostart',False),('duration',480.),('colors',['green','blue','red']),
                    ('map_offset_x',2.4),('map_offset_y',1.4),('push_speed',.40),
                    ('report_file','/tmp/cube_mission_latest.json')]:self.declare_parameter(k,v)
        self.offset=(float(self.get_parameter('map_offset_x').value),float(self.get_parameter('map_offset_y').value))
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose');self.nav_handle=None
        self.nav_through=ActionClient(self,NavigateThroughPoses,'/navigate_through_poses')
        self.clearers=[self.create_client(ClearEntireCostmap,name) for name in ['/local_costmap/clear_entirely_local_costmap','/global_costmap/clear_entirely_global_costmap']]
        self.vel=self.create_publisher(Twist,'/mission/cmd_vel',10)
        self.mode_pub=self.create_publisher(String,'/mission/control_mode',10)
        self.status_pub=self.create_publisher(String,'/mission/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cloud=self.create_publisher(PointCloud2,'/perception/cube_obstacles',2)
        self.create_subscription(String,'/perception/cubes',self.observe,10)
        self.create_subscription(Odometry,'/odom',self.odometry,10)
        self.scan_points = ()
        self.last_scan_wall = 0.
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_service(Trigger,'/mission/start',self.start)
        self.create_service(Trigger,'/mission/stop',self.stop)
        self.create_timer(.5,self.publish_obstacles)
        self.nav_active=False
        self.create_subscription(Bool,'/lifecycle_manager_navigation/managed_nodes_activated',self.nav_state,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.requested=bool(self.get_parameter('autostart').value);self.aborted=False;self.running=False
        self.observations={};self.visual_observations={};self.candidates={};self.pairs={};self.odom=None;self.started=None;self.sim_started=None
        self.state='READY';self.active=None;self.mode='nav';self.delivered=[];self.failures=[];self.events=[];self.last_camera_wall=0
        self.create_timer(1.,self.publish_status)
        self.get_logger().info('Ready: /mission/start and /mission/stop (std_srvs/Trigger)')
    def start(self,req,res):
        res.success=not self.running and self.started is None
        if res.success:self.requested=True
        res.message='Mission requested' if res.success else 'Already started; reset simulation for a new run'
        return res
    def stop(self,req,res):self.aborted=True;self.set_mode('stop');res.success=True;res.message='Stop requested';return res
    def nav_state(self,msg):self.nav_active=msg.data
    def odometry(self,msg):self.odom=msg
    def scan(self, msg):
        # LiDAR and base_footprint have the same planar origin in this robot.
        self.scan_points = tuple(
            (r * math.cos(msg.angle_min + i*msg.angle_increment),
             r * math.sin(msg.angle_min + i*msg.angle_increment))
            for i, r in enumerate(msg.ranges) if msg.range_min <= r <= msg.range_max
        )
        self.last_scan_wall = time.monotonic()

    def cube_has_wall_clearance(self, observation, speed, turn):
        if time.monotonic() - self.last_scan_wall > .6:
            return False
        cx, cy = observation['x'], observation['y']
        # Project both the lead face and the side swept by a rotating pusher.
        # The cube can be rotated, so use its 12.7 cm circumscribed radius.
        for dt in (0., .2, .4, .6):
            angle = turn*dt
            c, s = math.cos(angle), math.sin(angle)
            distance = speed*dt
            x = distance*math.cos(angle/2) + c*cx - s*cy
            y = distance*math.sin(angle/2) + s*cx + c*cy
            if any((px-x)**2 + (py-y)**2 < .165**2 for px, py in self.scan_points):
                return False
        return True

    def observe(self,msg):
        data=json.loads(msg.data);self.last_camera_wall=time.monotonic()
        stamp=data['stamp']['sec']+data['stamp']['nanosec']*1e-9
        for hint in reversed(data.get('candidates',[])):
            self.candidates[hint['color']]={'data':hint,'wall':time.monotonic(),'stamp':stamp}
        for d in data['detections']:
            self.visual_observations[d['color']]={'data':d,'wall':time.monotonic(),'stamp':stamp}
            if d.get('position_map') is not None:self.observations[d['color']]={'data':d,'wall':time.monotonic(),'stamp':stamp}
        for z in data.get('zones',[]):
            d=next((d for d in data['detections'] if d['color']==z['color']),None)
            if d and d.get('position_map') and z.get('position_map'):
                self.pairs[z['color']]={'cube':d,'zone':z,'stamp':stamp,'wall':time.monotonic()}
    def world(self,x,y):return (x+self.offset[0],y+self.offset[1])
    def simtime(self):return self.get_clock().now().nanoseconds*1e-9
    def set_mode(self,mode):self.mode=mode;self.mode_pub.publish(String(data=mode))
    def command(self,v=0.,w=0.):
        self.mode_pub.publish(String(data=self.mode));m=Twist();m.linear.x=float(clamp(v,-.8,.8));m.angular.z=float(clamp(w,-1.5,1.5));self.vel.publish(m)
    def event(self,state,**details):
        self.state=state;entry={'state':state,'color':self.active,'elapsed_s':round(time.monotonic()-self.started,2) if self.started else 0,**details};self.events.append(entry)
        self.get_logger().info(json.dumps(entry));self.publish_status();self.write_report()
    def write_report(self):
        report={'state':self.state,'delivered':self.delivered,'failures':self.failures,'elapsed_s':round(time.monotonic()-self.started,2) if self.started else 0,'events':self.events}
        p=Path(self.get_parameter('report_file').value);p.parent.mkdir(parents=True,exist_ok=True)
        tmp=p.with_suffix(p.suffix+'.tmp');tmp.write_text(json.dumps(report,indent=2));tmp.replace(p)
    def publish_status(self):
        elapsed=time.monotonic()-self.started if self.started else 0
        self.status_pub.publish(String(data=json.dumps({'state':self.state,'active_color':self.active,'elapsed_s':round(elapsed,1),'sim_elapsed_s':round(self.simtime()-self.sim_started,1) if self.sim_started else 0,'delivered':self.delivered,'failures':self.failures})))
    def publish_obstacles(self):
        # Observed cubes and remembered deliveries; omit active contact geometry.
        points=[]
        # Confirmed delivery reserves the entire public target zone permanently.
        # Camera observations may expire while returning for another cube; Nav2
        # must still avoid sweeping through any already occupied target.
        for color in self.delivered:
            tx,ty=self.world(2.35,{'red':1.2,'green':0.,'blue':-1.2}[color])
            for ix in range(13):
                for iy in range(13):points.append((tx-.30+.05*ix,ty-.30+.05*iy,.09))
        # The LiDAR plane passes above the cubes. Keep untouched cubes in the
        # costmap even before their first camera observation.
        for color, y in CUBE_ROWS.items():
            if color in self.delivered or color in self.observations or (color==self.active and self.mode=='push'):
                continue
            x, y = self.world(-1.6, y)
            points.extend((x+dx, y+dy, .09) for dx in (-.12, -.06, 0., .06, .12)
                          for dy in (-.12, -.06, 0., .06, .12))
        for color,item in self.observations.items():
            if color==self.active and self.mode=='push':continue
            if time.monotonic()-item['wall']>120:continue
            p=item['data']['position_map']
            for dx in (-.12, -.06, 0., .06, .12):
                for dy in (-.12, -.06, 0., .06, .12):
                    points.append((p['x']+dx, p['y']+dy, .09))
        h=Header();h.frame_id='map';h.stamp=self.get_clock().now().to_msg()
        self.cloud.publish(point_cloud2.create_cloud_xyz32(h,points))
    def check(self):
        if self.aborted:raise MissionFailure('Stopped by operator')
        if self.started and time.monotonic()-self.started>float(self.get_parameter('duration').value):raise MissionFailure('480-second wall-time mission deadline reached')
    def spin(self,seconds=.05):
        until=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<until:
            self.check();self.mode_pub.publish(String(data=self.mode));rclpy.spin_once(self,timeout_sec=min(.05,max(0,until-time.monotonic())))
    def pose(self):
        try:
            t=self.tf.lookup_transform('map','base_footprint',Time())
            return t.transform.translation.x,t.transform.translation.y,yaw_of(t.transform.rotation)
        except TransformException:return None
    def cube(self,color,max_age=.8):
        item=self.observations.get(color)
        if item and self.simtime()-item['stamp']<max_age and time.monotonic()-item['wall']<4:
            d=item['data'];p=d['position_map'];return (p['x'],p['y'],d)
        return None
    def visual_cube(self,color):
        item=self.visual_observations.get(color)
        if item and self.simtime()-item['stamp']<.8 and time.monotonic()-item['wall']<3:
            d=item['data'];p=d['position_base'];return (p['x'],p['y'],d)
        return None
    def pair(self,color):
        p=self.pairs.get(color)
        if p and self.simtime()-p['stamp']<.6 and time.monotonic()-p['wall']<3:return p
        return None
    def wait_future(self,future,timeout):
        end=time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:self.spin()
        if not future.done():raise MissionFailure('Action response timed out')
        return future.result()
    def goto(self,x,y,yaw,timeout=100):
        self.set_mode('nav');self.command()
        for client in self.clearers:
            if client.service_is_ready():self.wait_future(client.call_async(ClearEntireCostmap.Request()),3)
        self.spin(.5)
        g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=self.get_clock().now().to_msg()
        g.pose.pose.position.x=float(x);g.pose.pose.position.y=float(y);g.pose.pose.orientation.z=math.sin(yaw/2);g.pose.pose.orientation.w=math.cos(yaw/2)
        self.event('NAVIGATE',goal=[round(x,3),round(y,3),round(yaw,3)])
        h=self.wait_future(self.nav.send_goal_async(g),10)
        if not h.accepted:raise MissionFailure('Nav2 rejected approach goal')
        self.nav_handle=h;f=h.get_result_async();end=time.monotonic()+timeout
        while not f.done() and time.monotonic()<end:self.spin()
        if not f.done():
            self.wait_future(h.cancel_goal_async(),5);self.nav_handle=None;raise MissionFailure('Nav2 approach timed out')
        self.nav_handle=None;result=f.result()
        if result.status!=4:raise MissionFailure(f'Nav2 failed ({result.status}): {result.result.error_msg}')
    def return_to_cube(self,color,timeout=120):
        # One continuous path through the gaps; only the final camera pose
        # requires a heading. Intermediate checkpoints must not stop and spin.
        x,y,pickup_yaw=pickup_pose(color)
        side = -1 if CUBE_ROWS[color] < 0 else 1
        # Clear each partition before bending toward the next waypoint.
        points = [(1.55, -.40), (.40, -.42), (.05, 0.), (-.95, 0.),
                  (-1.55, .22*side), (-2.14, .75*side),
                  (-2.25, 1.08*side), (x, y)]
        self.set_mode('nav');self.command()
        for client in self.clearers:
            if client.service_is_ready():self.wait_future(client.call_async(ClearEntireCostmap.Request()),3)
        self.spin(.5)
        goal=NavigateThroughPoses.Goal()
        goal.poses.header.frame_id='map';goal.poses.header.stamp=self.get_clock().now().to_msg()
        for i,(x,y) in enumerate(points):
            yaw=math.atan2(points[i+1][1]-y,points[i+1][0]-x) if i+1<len(points) else pickup_yaw
            pose=PoseStamped();pose.header=goal.poses.header
            pose.pose.position.x,pose.pose.position.y=self.world(x,y)
            pose.pose.orientation.z=math.sin(yaw/2);pose.pose.orientation.w=math.cos(yaw/2)
            goal.poses.goals.append(pose)
        self.event('TRANSIT',next_color=color,waypoints=points)
        handle=self.wait_future(self.nav_through.send_goal_async(goal),10)
        if not handle.accepted:raise MissionFailure('Nav2 rejected continuous transit')
        self.nav_handle=handle;future=handle.get_result_async();end=time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:self.spin()
        if not future.done():
            self.wait_future(handle.cancel_goal_async(),5);self.nav_handle=None
            raise MissionFailure('Continuous transit timed out')
        self.nav_handle=None;result=future.result()
        if result.status!=4:raise MissionFailure(f'Continuous transit failed ({result.status}): {result.result.error_msg}')
    def acquire(self,color,timeout=16):
        self.event('ACQUIRE');self.set_mode('push');self.command()
        end=time.monotonic()+timeout;stable=[];last_stamp=None;last_log=0.
        if self.odom is None:raise MissionFailure('No odometry for bounded camera search')
        origin=yaw_of(self.odom.pose.pose.orientation);direction=-1.;sweep=0
        known=self.observations.get(color);pose=self.pose()
        if known and pose:
            p=known['data']['position_map']
            direction=1. if wrap(math.atan2(p['y']-pose[1],p['x']-pose[0])-pose[2])>0 else -1.
        # Search stays within 0.5 rad of the starting odometry heading.
        offsets=[direction*.4,-direction*.4,0.]
        while time.monotonic()<end:
            c=self.visual_cube(color)
            now=time.monotonic()
            if now-last_log>3:
                item=self.observations.get(color)
                self.get_logger().info(json.dumps({'phase':'acquire_feedback','metric_ready':c is not None,
                    'stable_frames':len(stable),'image_age_sim':round(self.simtime()-item['stamp'],3) if item else None,
                    'receipt_age_wall':round(now-item['wall'],3) if item else None,
                    'bearing':c[2]['bearing_rad'] if c else None}))
                last_log=now
            if c:
                stamp=self.visual_observations[color]['stamp']
                if stamp!=last_stamp:stable.append(c);last_stamp=stamp
                bearing=c[2]['bearing_rad']
                self.command(0.,clamp(.6*bearing,-.15,.15) if abs(bearing)>.06 else 0.)
                if abs(bearing)<.08 and stable_cube_observations(stable):
                    self.command()
                    mapped=self.cube(color)
                    if mapped is not None:return mapped
            else:
                relative=wrap(yaw_of(self.odom.pose.pose.orientation)-origin)
                if abs(relative)>.65:break
                hint=self.candidates.get(color)
                if hint and self.simtime()-hint['stamp']<.5 and time.monotonic()-hint['wall']<1.:
                    self.command(0.,clamp(.6*hint['data']['bearing_rad'],-.15,.15))
                else:
                    relative=wrap(yaw_of(self.odom.pose.pose.orientation)-origin)
                    target=offsets[min(sweep,len(offsets)-1)]
                    if abs(target-relative)<.06:
                        sweep+=1
                        if sweep>=len(offsets):break
                        target=offsets[sweep]
                    self.command(0.,clamp(1.5*(target-relative),-.30,.30))
            self.spin()
        self.command()
        raise MissionFailure(f'No stable camera detection for {color}; bounded search stopped')
    def backoff(self,distance=.22):
        self.set_mode('push');self.command();self.spin(.2)
        if self.odom is None:raise MissionFailure('No odometry for backing away')
        p=self.odom.pose.pose.position;x,y=p.x,p.y;yaw=yaw_of(self.odom.pose.pose.orientation);end=time.monotonic()+20
        while time.monotonic()<end:
            p=self.odom.pose.pose.position
            if math.hypot(p.x-x,p.y-y)>=distance:break
            self.command(-.14,clamp(1.5*wrap(yaw-yaw_of(self.odom.pose.pose.orientation)),-.3,.3));self.spin()
        self.command();self.spin(.3)
    def push_to(self, color, dest, match_zone=False, waypoints=()):
        cube = self.acquire(color)
        path = rounded_push_path(cube[:2], [*waypoints, dest])
        progress = 0
        lost_since = None
        blocked_since = None
        last_log = 0.
        contacted = False
        self.event('PUSH', destination=[round(v, 3) for v in dest])
        end = time.monotonic() + 135

        while time.monotonic() < end:
            self.check()
            cube, pose = self.cube(color, max_age=.35), self.pose()
            if cube is None or pose is None:
                self.command()
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since > 3:
                    raise MissionFailure('Camera/TF lost during push; stopped')
                self.spin()
                continue
            lost_since = None
            cx, cy, detection = cube
            pair = self.pair(color) if match_zone else None
            target = dest
            if pair:
                target = tuple(pair['zone']['position_map'][axis] for axis in ('x', 'y'))
            remaining = math.hypot(target[0] - cx, target[1] - cy)
            reached = pair is not None and delivered_inside(zone_relative_error(pair), (0., 0.), margin=.06)
            if reached or (not match_zone and remaining < .065):
                self.command()
                self.event('PUSH_REACHED', cube=[round(cx, 3), round(cy, 3)])
                self.backoff()
                return

            # Follow a point ahead of the measured cube, without stopping or
            # running another Nav2 goal when the route changes direction.
            progress = min(range(progress, min(progress + 25, len(path))),
                           key=lambda i: math.hypot(path[i][0] - cx, path[i][1] - cy))
            lookahead = progress
            distance = 0.
            while lookahead < len(path) - 1 and distance < .40:
                distance += math.dist(path[lookahead], path[lookahead + 1])
                lookahead += 1
            aim = path[lookahead] if lookahead < len(path) - 1 else target
            heading = math.atan2(aim[1] - cy, aim[0] - cx)
            yaw_error = wrap(heading - pose[2])
            bearing = detection['bearing_rad']
            turn = clamp(1.9*yaw_error + 2.4*bearing, -.55, .55)

            # Close the final centimetres at crawl speed. Stay in that mode
            # until camera measurements show the cube moving with the robot.
            forward = detection['position_base']['x']
            if math.dist((cx, cy), path[0]) > .045:
                contacted = True
            speed = min(float(self.get_parameter('push_speed').value), .30)
            if not contacted:
                # First close the gap straight onto the cube. Steering along
                # the delivery curve already would sweep a guide into its side.
                turn = clamp(3.0*bearing, -.30, .30)
                speed = min(speed, .12 if forward > .45 else .065)
                if abs(bearing) > .13:
                    speed = 0.
            elif forward > .44:
                speed = min(speed, .11)
            if abs(yaw_error) > .24 or abs(bearing) > .15:
                speed = min(speed, .13)
            if not match_zone:
                speed = waypoint_push_speed(speed, remaining)
            elif remaining < .32:
                speed = min(speed, .075 if pair else (.04 if remaining > .19 else 0.))
            # Do not swing the bumper sideways into the cube or continue
            # driving if it has slipped out of the front guides.
            if abs(bearing) > .36 or abs(yaw_error) > .65:
                self.command()
                raise MissionFailure(f'Lost centered contact with {color}; stopped')

            if not self.cube_has_wall_clearance(detection['position_base'], speed, turn):
                self.command()
                blocked_since = blocked_since or time.monotonic()
                if time.monotonic() - blocked_since > 2:
                    raise MissionFailure(f'Wall clearance too small to push {color}; stopped')
                self.spin()
                continue
            blocked_since = None

            if time.monotonic() - last_log > 2:
                self.get_logger().info(json.dumps({'phase':'push_feedback', 'cube':[round(cx,3),round(cy,3)],
                    'remaining':round(remaining,3), 'progress':progress, 'yaw_error':round(yaw_error,3),
                    'bearing':round(bearing,3), 'velocity':[round(speed,3),round(turn,3)]}))
                last_log = time.monotonic()
            self.command(speed, turn)
            self.spin()
        self.command()
        raise MissionFailure('Push progress timeout')

    def verify(self,color,target):
        self.event('VERIFY');self.set_mode('push');self.command();end=time.monotonic()+10;valid=0;last=None
        while time.monotonic()<end:
            pair=self.pair(color)
            if pair and pair['stamp']!=last:
                last=pair['stamp'];relative=zone_relative_error(pair)
                valid=valid+1 if delivered_inside(relative,(0.,0.)) else 0
                if valid>=4:
                    self.event('DELIVERY_CONFIRMED',relative_error_m=[round(v,4) for v in relative],frames=valid)
                    p=pair['cube']['position_map'];return p['x'],p['y'],pair['cube']
            self.spin()
        raise MissionFailure('Camera could not confirm cube fully inside matching visible target')
    def ready(self):
        self.event('WAITING_FOR_NAV2');end=time.monotonic()+120;stable_since=None
        while time.monotonic()<end:
            healthy=self.nav_active and self.nav.server_is_ready() and self.nav_through.server_is_ready() and self.pose() and self.odom and time.monotonic()-self.last_camera_wall<2.
            if healthy:
                stable_since=stable_since or time.monotonic()
                if time.monotonic()-stable_since>=3.:return
            else:stable_since=None
            self.spin()
        raise MissionFailure('Navigation, localization or camera not ready')
    def run(self):
        self.running=True
        try:
            self.ready();self.started=time.monotonic();self.sim_started=self.simtime();self.event('MISSION_STARTED')
            colors=list(self.get_parameter('colors').value)
            for index,color in enumerate(colors):
                if color not in ['red','green','blue']:raise MissionFailure('Unknown cube color')
                self.active=color;y={'red':1.2,'green':0.,'blue':-1.2}[color]
                try:
                    if index == 0:
                        x, pickup_y, yaw = pickup_pose(color)
                        self.goto(*self.world(x, pickup_y), yaw)
                    route = [self.world(*waypoint) for waypoint in push_route(color)]
                    if color == 'red':
                        # There is room to re-stage south of the red cube
                        # before the sharp turn. Avoid swinging the guides into
                        # the cube while it is pressed against the bumper.
                        self.push_to(color, route[-2], waypoints=route[:-2])
                        cube = self.cube(color)
                        if cube is None:
                            raise MissionFailure('No fresh red cube position after backing away')
                        heading = math.atan2(route[-1][1] - cube[1], route[-1][0] - cube[0])
                        self.goto(cube[0] - .55*math.cos(heading), cube[1] - .55*math.sin(heading), heading)
                        route = route[-1:]
                    self.push_to(color, self.world(2.35, y), match_zone=True, waypoints=route)
                    c=self.verify(color,self.world(2.35,y));self.delivered.append(color)
                    self.event('DELIVERED',cube=[round(c[0],3),round(c[1],3)])
                    # Return through both gaps before approaching the next initial region.
                    if index+1<len(colors):self.return_to_cube(colors[index+1])
                except MissionFailure as exc:
                    self.failures.append({'color':color,'reason':str(exc)});raise
            self.event('COMPLETE')
        except MissionFailure as exc:
            self.set_mode('stop');self.command()
            self.event('FAILED',reason=str(exc))
        except Exception as exc:
            self.set_mode('stop');self.command()
            self.event('FAILED',reason=f'{type(exc).__name__}: {exc}')
        finally:
            self.set_mode('stop');self.command()
            if self.nav_handle is not None:
                f=self.nav_handle.cancel_goal_async()
                until=time.monotonic()+3
                while not f.done() and time.monotonic()<until:rclpy.spin_once(self,timeout_sec=.05)
            self.set_mode('stop');self.command();self.running=False
            self.write_report()
            self.publish_status()

def main():
    rclpy.init();n=Mission()
    try:
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.1)
            if n.requested and n.started is None and not n.running:n.requested=False;n.run()
    except KeyboardInterrupt:
        n.set_mode('stop');n.command()
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
