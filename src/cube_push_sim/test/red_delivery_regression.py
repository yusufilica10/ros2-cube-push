#!/usr/bin/env python3
"""Development fixture ONLY: moves cubes before a partial red-delivery test.

Not an official timed run. Start competition.launch.py mission:=false first.
Ground truth is used only for fixture setup and independent test measurement.
The Mission controller receives camera, odometry, TF and normal Nav2 feedback.
"""
import json,math,subprocess,sys,time,threading
from pathlib import Path
import rclpy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission import Mission
from evaluate_run import evaluate
ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'docs/runs/red_clearance';OUT.mkdir(parents=True,exist_ok=True)

def gz(args):return subprocess.run(['gz',*args],capture_output=True,text=True,timeout=15,check=True)
def snapshot():return json.loads(gz(['topic','-t','/world/competition/dynamic_pose/info','-e','-n','1','--json-output']).stdout)
def setup(name,x,y,yaw=0):
 req=f'name: "{name}", position: {{x: {x}, y: {y}, z: 0.09}}, orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}'
 out=gz(['service','-s','/world/competition/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','5000','--req',req])
 if 'true' not in out.stdout:raise RuntimeError(out.stdout+out.stderr)

def main():
 gz(['service','-s','/world/competition/control','--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean','--timeout','2000','--req','pause: false'])
 # Deliberately place green near its target's LEFT edge, toward the red lane.
 setup('green_cube',2.20,0.,math.pi/4);setup('blue_cube',2.26,-1.11);setup('red_cube',1.75,-.55)
 time.sleep(1)
 before=snapshot();(OUT/'before.json').write_text(json.dumps(before,indent=2))
 origins={p['name']:p['position'] for p in before['pose'] if p.get('name') in ('green_cube','blue_cube')}
 max_motion={name:0. for name in origins};samples=0
 stream=subprocess.Popen(['gz','topic','-t','/world/competition/dynamic_pose/info','-e','--json-output'],stdout=subprocess.PIPE,text=True)
 def observe():
  nonlocal samples
  buf=''
  for line in stream.stdout:
   buf+=line
   try:d=json.loads(buf)
   except json.JSONDecodeError:continue
   buf='';samples+=1
   for p in d.get('pose',[]):
    if p.get('name') in origins:
     a=origins[p['name']];b=p['position']
     max_motion[p['name']]=max(max_motion[p['name']],math.hypot(a['x']-b['x'],a['y']-b['y']))
 worker=threading.Thread(target=observe,daemon=True);worker.start()
 rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p',f'report_file:={OUT}/mission.json'])
 n=Mission();error=None
 try:
  n.ready();n.started=time.monotonic();n.sim_started=n.simtime();n.active='red';n.delivered=['green','blue'];n.event('PARTIAL_TEST_STARTED')
  n.goto(*n.world(1.75,-1.20),math.pi/2)
  n.acquire('red');n.push_to('red',n.world(1.75,.75));n.push_to('red',n.world(2.35,1.2),match_zone=True)
  n.verify('red',n.world(2.35,1.2));n.delivered.append('red');n.event('PARTIAL_TEST_COMPLETE')
 except Exception as exc:
  error=f'{type(exc).__name__}: {exc}';n.event('FAILED',reason=error)
 finally:
  n.set_mode('stop');n.command();n.spin(.3);n.destroy_node();rclpy.shutdown()
  after=snapshot();stream.terminate();worker.join(timeout=3)
 result={'test':'Partial red delivery with prepositioned delivered cubes; NOT full timed mission',
         'error':error,'physical':evaluate(after),'max_other_cube_displacement_m':max_motion,'pose_samples':samples}
 result['passed']=error is None and result['physical']['delivered_count']==3 and samples>20 and all(d<.003 for d in max_motion.values())
 (OUT/'after.json').write_text(json.dumps(after,indent=2));(OUT/'result.json').write_text(json.dumps(result,indent=2))
 print(json.dumps(result,indent=2));return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
