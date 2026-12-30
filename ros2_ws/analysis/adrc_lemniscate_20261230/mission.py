"""Local, isolated PhoenixDrone Gazebo SITL only. Stop the owned sim after capture."""
import gc
import os
from pathlib import Path
import json, math
from path8 import Course
from phoenix_tailsitter_control.qos import PX4_INPUT_QOS
from phoenix_tailsitter_control.frames import attitude_px4_to_ts
from phoenix_tailsitter_control.position_control import tailsitter_heading_from_attitude
from px4_msgs.msg import TrajectorySetpoint
import subprocess
import sys
import time
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray
from px4_msgs.msg import (
    ActuatorMotors, ActuatorServos, VehicleAngularVelocity, VehicleAttitude,
    VehicleLocalPosition, VehicleControlMode, VehicleLandDetected, OffboardControlMode,
)
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.double_pb2 import Double
from gz.msgs10.actuators_pb2 import Actuators

dest = Path(sys.argv[1]).resolve()
root = Path(__file__).resolve().parents[3]
bin_dir = root / 'build/px4_sitl_default/bin'
if os.getenv('ROS_DOMAIN_ID') != '84' or not os.getenv('GZ_PARTITION','').startswith('figure8_sitl_'):
    raise SystemExit('Isolated SITL environment required')
now = time.monotonic
rclpy.init()
node = rclpy.create_node('adrc_sitl_recorder')
gazebo = GzNode()
data = {name: [] for name in ['pose', 'esc', 's0', 's1', 'debug', 'motors', 'servos',
                              'heartbeat', 'pos', 'omega', 'att', 'mode', 'land']}
def pose(m):
    stamp = m.header.stamp
    for p in m.pose:
        if p.name == 'phoenixdrone_alpha_0':
            v, q = p.position, p.orientation
            data['pose'].append([now(), stamp.sec+stamp.nsec*1e-9,
                                 v.x, v.y, v.z, q.w, q.x, q.y, q.z])
            break
gazebo.subscribe(Pose_V, '/world/stars_ts/dynamic_pose/info', pose)
gazebo.subscribe(Actuators, '/phoenixdrone_alpha_0/command/motor_speed',
                 lambda m: data['esc'].append([now(), *list(m.velocity[:2])]) if len(m.velocity)>=2 else None)
gazebo.subscribe(Double, '/model/phoenixdrone_alpha_0/servo_0',
                 lambda m: data['s0'].append([now(), m.data]))
gazebo.subscribe(Double, '/model/phoenixdrone_alpha_0/servo_1',
                 lambda m: data['s1'].append([now(), m.data]))
best = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
def listen(name, typ, topic, values, qos=200):
    def receive(m):
        data[name].append([now(), *values(m)])
    node.create_subscription(typ, topic, receive, qos)
listen('debug', Float64MultiArray, '/phoenix_tailsitter/adrc_debug', lambda m: m.data)
for name, typ in [('motors', ActuatorMotors), ('servos', ActuatorServos)]:
    listen(name, typ, '/fmu/in/actuator_'+name,
           lambda m: (m.timestamp, m.timestamp_sample, *m.control[:2]))
listen('heartbeat', OffboardControlMode, '/fmu/in/offboard_control_mode',
       lambda m: (m.timestamp, m.direct_actuator))
listen('pos', VehicleLocalPosition, '/fmu/out/vehicle_local_position',
       lambda m: (m.timestamp, m.x, m.y, m.z, m.vx, m.vy, m.vz,
                  m.xy_valid, m.z_valid, m.v_xy_valid, m.v_z_valid), best)
listen('omega', VehicleAngularVelocity, '/fmu/out/vehicle_angular_velocity',
       lambda m: (m.timestamp, m.timestamp_sample, *m.xyz), best)
listen('att', VehicleAttitude, '/fmu/out/vehicle_attitude',
       lambda m: (m.timestamp, *m.q), best)
listen('mode', VehicleControlMode, '/fmu/out/vehicle_control_mode',
       lambda m: (m.timestamp, m.flag_armed, m.flag_control_offboard_enabled,
                  m.flag_control_allocation_enabled), best)
listen('land', VehicleLandDetected, '/fmu/out/vehicle_land_detected',
       lambda m: (m.timestamp, m.landed, m.ground_contact), best)
settings=json.loads((dest/'run.json').read_text())
course=Course(settings['speed'],settings['laps'],settings['fixed'])
origin=None
heading=None
data['issued']=[]
publisher=node.create_publisher(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',PX4_INPUT_QOS)
def publish():
    global origin,heading
    if not data['pos'] or not data['att']:return
    stamp=now()
    if origin is None or not data['debug']:
        origin=np.array(data['pos'][-1][2:5],float)
        heading=tailsitter_heading_from_attitude(attitude_px4_to_ts(data['att'][-1][2:6]))
    t=stamp-data['debug'][0][0] if data['debug'] else 0.
    p,v,a,j,y,dy=course.at(t,heading)
    if not data['debug']:
        a=np.zeros(3)
    msg=TrajectorySetpoint()
    msg.timestamp=node.get_clock().now().nanoseconds//1000
    msg.position=(origin+p).tolist()
    msg.velocity=v.tolist()
    msg.acceleration=a.tolist()
    msg.jerk=j.tolist()
    msg.yaw=float(y)
    msg.yawspeed=float(dy)
    publisher.publish(msg)
    data['issued'].append([stamp,t,*p,*v,*a,y,dy,*origin])
node.create_timer(1/settings['reference_hz'],publish)
def command(*args):
    pid = int(os.environ['TEST_PX4_PID'])
    proc = Path('/proc') / str(pid)
    if ((proc / 'exe').resolve() != bin_dir/'px4' or
            (proc / 'cwd').resolve() != Path.cwd() or
            Path.cwd().parent != bin_dir.parent / 'rootfs' or
            not Path.cwd().name.startswith('adrc-')):
        raise RuntimeError('Local test PX4 has changed, refusing to command it')
    print('SITL commander', *args, flush=True)
    subprocess.run([str(bin_dir / 'px4-commander'), *args], timeout=4, check=True)
def spin():
    rclpy.spin_once(node, timeout_sec=.01)
def capture():
    start = now()
    last_cmd = start
    last_log = start - 3
    while now() - start < 55:
        spin()
        if now()-last_log > 3:
            print('Waiting for simulator', {k:len(v) for k,v in data.items()}, flush=True)
            last_log = now()
        if data['debug']:
            break
        if (not all(data[k] for k in ('pose','heartbeat','pos','mode','att','omega'))
            or now()-data['pose'][-1][0] > .25
            or now()-data['heartbeat'][-1][0] > .1
            or not data['heartbeat'][-1][2]
            or now()-data['heartbeat'][0][0] < 2.5
            or now()-last_cmd < 1.3):
            continue
        q = data['pose'][-1]
        if q[6]**2 + q[7]**2 > .00008:
            print('Vehicle is not upright on the ground', q)
            return 'unstable_on_ground'
        mode = data['mode'][-1]
        if not mode[3]:
            command('mode', 'offboard')
        elif not mode[2] and not mode[4]:
            command('arm')
        last_cmd = now()
    if not data['debug']:
        return 'no_active_control'
    t0 = data['debug'][0][0]
    baseline = np.array(data['pose'][-1][2:5])
    print('Active. Initial Gazebo ENU', baseline, flush=True)
    print('Origin',origin,heading,flush=True)
    (dest/'timing.json').write_text(json.dumps(dict(start_wall=t0,orig=origin.tolist(),heading=heading,
        entry=course.start-course.ramp,track=course.start,end=course.end,done=course.done,
        center=course.center.tolist()))+'\n')
    next_log = 0
    while now()-t0 < course.done+.15:
        spin()
        t = now()-t0
        xyz = np.array(data['pose'][-1][2:5]) - baseline
        if t >= next_log:
            ref=course.at(t,heading)[0]
            phase='climb' if t<course.climb else 'hold' if t<course.start-course.ramp else 'entry' if t<course.start else 'track' if t<course.end else 'stop'
            des=ref[[1,0,2]] * [1.,1.,-1.]
            print(f'{phase} error at model base {np.linalg.norm(xyz-des):.2f} m',end=' ')
            print(f't={t:.2f} ENU={xyz.round(3)} NED error={np.round(data["debug"][-1][23:26],3)} '
                  f'cycles={len(data["debug"])}', flush=True)
            next_log += 2
        if now()-data['debug'][-1][0] > .35 or now()-data['pose'][-1][0] > .4:
            return 'stream_stopped'
        pose_entry = data['pose'][-1]
        if 1-2*(pose_entry[6]**2+pose_entry[7]**2) < .12:
            return 'excess_tilt'
        if np.linalg.norm(xyz[:2]) > 26. or not -.35 < xyz[2] < 18. or (t>12. and xyz[2]<2.):
            return 'outside_test_volume'
        if data['mode'][-1][2:5] != [True,True,False] and t>.5:
            return 'mode_lost'
    return 'complete'
result = 'interrupted'
try:
    # The recorder holds large Python lists. Avoid cyclic GC pauses while
    # recording. This is confined to the logger process, never the controller.
    gc.collect()
    gc.disable()
    result = capture()
finally:
    gc.enable()
    print('Outcome', result, {k:len(v) for k,v in data.items()}, flush=True)
    np.savez(dest / 'samples.npz', result=result,
                        **{k:np.asarray(v, dtype=float) for k,v in data.items()})
    node.destroy_node()
    rclpy.shutdown()
if result != 'complete':
    sys.exit(2)

