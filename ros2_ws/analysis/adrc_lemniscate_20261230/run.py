"""Isolated simulation of the installed ADRC with external trajectory setpoints."""
from pathlib import Path
import argparse
import json
import os
import re
import shutil
import signal
import subprocess as sp
import sys
import time

from path8 import Course

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
BUILD=ROOT/'build/px4_sitl_default'
CONFIG=ROOT/'ros2_ws/src/phoenix_tailsitter_control/launch/tailsitter_adrc_takeoff.launch.py'


def run(opt):
    if not __debug__ or not re.fullmatch(r'[a-zA-Z0-9_]+',opt.label):
        raise SystemExit('Use a simple, unused name')
    for exe in ('px4','MicroXRCEAgent','adrc_tailsitter'):
        if not sp.run(['pgrep','-x',exe],stdout=sp.DEVNULL).returncode:
            raise SystemExit(f'Other {exe} process detected')
    dest=HERE/opt.label
    dest.mkdir()
    course=Course(opt.speed,opt.laps,opt.fixed)
    # The installed takeoff launcher pins the same SDF, EKF2, ROS 2 node and
    # rates. Only redirect its setpoint input in this temporary launch copy.
    source=CONFIG.read_text()
    assert source.count("'setpoint_source': 'takeoff'")==1
    launch=dest/'demo.launch.py'
    launch.write_text(source.replace("'setpoint_source': 'takeoff'","'setpoint_source': 'trajectory'"))
    env={k:v for k,v in os.environ.items() if not k.startswith('PX4_')}
    env.update(ROS_DOMAIN_ID='84',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_IP='127.0.0.1',
               GZ_PARTITION='figure8_sitl_'+opt.label,ROS_LOG_DIR=str(dest/'ros_logs'),
               PX4_UXRCE_DDS_PORT='19184',RCUTILS_COLORIZED_OUTPUT='0')
    args=['ros2','launch',str(launch),'airframe:=tailsitter','profile:=baro',
          'attitude_rate_hz:=400','output_enabled:=true','headless:='+str(not opt.gui).lower(),
          f'seed:={opt.seed}',f'px4_root:={ROOT}']
    log=dest/'launch.log'
    print('Launching',opt,'pid',os.getpid(),flush=True)
    with log.open('w') as out:
        proc=sp.Popen(args,cwd=dest,env=env,stdout=out,stderr=sp.STDOUT,start_new_session=True)
        try:
            for _ in range(200):
                s=log.read_text(errors='replace')
                if proc.poll() is not None or 'Traceback (' in s:raise RuntimeError(s[-1200:])
                if 'Startup script returned successfully' in s and 'ADRC attitude 400 Hz, position 100 Hz, source=trajectory' in s: break
                time.sleep(.25)
            else:raise RuntimeError('Timeout: '+s[-800:])
            assert 'world: stars_ts, model: phoenixdrone_alpha_0' in s and 'SYS_AUTOSTART=4023' in s
            assert 'ignored!' not in s and 'ODE INTERNAL ERROR' not in s
            pid=int(sp.check_output(['pgrep','-x','px4']).decode().strip())
            fs=Path(f'/proc/{pid}/cwd').resolve()
            assert fs.parent==BUILD/'rootfs' and fs.name.startswith('adrc-baro-')
            assert Path(f'/proc/{pid}/exe').resolve()==BUILD/'bin/px4' and os.getsid(pid)==proc.pid
            sdf=(fs/'models/phoenixdrone_alpha/model.sdf').resolve()
            assert sdf==ROOT/'Tools/simulation/gz/models/phoenixdrone_alpha/model.tailsitter.sdf'
            for key,value in [('IMU_INTEG_RATE',500),('SIM_GZ_EC_MAX1',1885),('EKF2_HGT_REF',0),('EKF2_BARO_NOISE',.1)]:
                raw=sp.check_output([BUILD/'bin/px4-param','show','-q',key],env=env,cwd=fs,text=True)
                assert abs(float(raw.strip().splitlines()[-1])-value)<.0001
            env['TEST_PX4_PID']=str(pid)
            meta=dict(**vars(opt), model=str(sdf), rootfs=str(fs),sim_pid=pid,launch_pid=proc.pid,
                      partition=env['GZ_PARTITION'],track_start_s=course.start,track_end_s=course.end,
                      center_ned=course.center.tolist(),inner=400,outer=100)
            (dest/'run.json').write_text(json.dumps(meta,indent=2)+'\n')
            print('SITL verified, run',dest,flush=True)
            if opt.gui and (HERE/'camera.py').exists():
                camera=sp.Popen([sys.executable,'-u',HERE/'camera.py',dest],env=env,cwd=dest,
                                stdout=(dest/'camera.log').open('w'),stderr=sp.STDOUT)
            with (dest/'capture.log').open('w') as rec:
                result=sp.run([sys.executable,'-u',HERE/'mission.py',dest],env=env,cwd=fs,
                              stdout=rec,stderr=sp.STDOUT,timeout=80+course.done)
            print((dest/'capture.log').read_text()[-630:],flush=True)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=13)
                except sp.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    proc.wait(timeout=7)
    ulgs=sorted(fs.glob('log/*/*.ulg'))
    if ulgs:shutil.copy2(ulgs[-1],dest/'flight.ulg')
    return result.returncode


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('label')
    ap.add_argument('--speed',type=float,default=6.)
    ap.add_argument('--laps',type=int,default=8)
    ap.add_argument('--gui',action='store_true')
    ap.add_argument('--fixed',action='store_true')
    ap.add_argument('--seed',type=int,default=52212)
    ap.add_argument('--reference-hz',type=float,default=100.)
    sys.exit(run(ap.parse_args()))
