"""Record a Gazebo GUI lap. The reference is a visual-only model, without collisions."""
import json, math, time, sys
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.gui_camera_pb2 import GUICamera
from gz.msgs10.entity_factory_pb2 import EntityFactory
from path8 import Course

node=Node()
dest=Path(sys.argv[1])
cfg=json.loads((dest/'run.json').read_text())
course=Course(cfg['speed'],cfg['laps'],cfg['fixed'])
def call(service,request,timeout=2000):
    ok,r=node.request(service,request,type(request),Boolean,timeout)
    return ok and r.data
def draw():
    points=[course.sample(i*course.lap_time/168).position for i in range(169)]
    parts=[]
    for i,(a,b) in enumerate(zip(points,points[1:])):
        dn,de=(b-a)[:2]
        n,e,_=(a+b)/2
        yaw=math.atan2(dn,de)
        color='0.01 0.34 0.51 1'
        parts.append(f'''<visual name="seg{i}"><pose>{e} {n} 10.01 0 0 {yaw}</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><box><size>{math.hypot(dn,de)+.006} 0.07 0.009</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse>
        <emissive>0 0.13 0.21 1</emissive></material></visual>''')
    sdf='<sdf version="1.9"><model name="reference_path"><static>true</static><link name="path">'+''.join(parts)+'</link></model></sdf>'
    print('Reference',call('/world/stars_ts/create',EntityFactory(sdf=sdf)))
def camera():
    x,y=course.nadir
    r=GUICamera()
    r.pose.position.x=x
    r.pose.position.y=y-1.25
    r.pose.position.z=19.65
    q=r.pose.orientation
    pitch=math.atan2(9.4,1.25)
    q.x=-math.sin(pitch/2)/math.sqrt(2)
    q.y=-q.x
    q.w=q.z=math.cos(pitch/2)/math.sqrt(2)
    print('View',call('/gui/move_to/pose',r,3000))
def wait_until(t):
    time.sleep(max(0.,t-time.monotonic()))
draw()
for i in range(300):
    if (dest/'timing.json').is_file():break
    time.sleep(.2)
else:raise SystemExit('No mission')
t=json.loads((dest/'timing.json').read_text())['start_wall']
frames=dest/'frames'
frames.mkdir(exist_ok=True)
wait_until(t+9.)
camera()
start=t+course.start-1.
num=0
for i in range(round((course.lap_time+2)*10)):
    wait_until(start+.1*i)
    if call('/gui/screenshot',StringMsg(data=str(frames)),600):num+=1
    elif i>3 and not num:break
    elif time.monotonic()>start+.1*i+2:break
print('Captured',num)
