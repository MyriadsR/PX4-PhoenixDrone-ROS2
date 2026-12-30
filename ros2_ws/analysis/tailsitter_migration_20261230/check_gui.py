"""Smoke-test the graphical launch path without enabling control or arming."""
import os
import json
import sys
from pathlib import Path
import signal
import subprocess as sp
import time

here = Path(__file__).resolve().parent
if any(sp.call(['pgrep', '-x', name], stdout=sp.DEVNULL) == 0
       for name in ('px4', 'MicroXRCEAgent', 'adrc_tailsitter')):
    raise SystemExit('Another simulator is running')
env = dict(os.environ, ROS_DOMAIN_ID='84', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
           GZ_IP='127.0.0.1', PX4_UXRCE_DDS_PORT='19184', ROS_LOG_DIR=str(here/'gui_logs'))
env.pop('GZ_PARTITION', None)
airframe = sys.argv[1] if len(sys.argv)>1 else 'tailsitter'
assert airframe in ('tailsitter','legacy')
legacy = airframe=='legacy'
log = here/f'gui_{airframe}.log'
with log.open('w') as stream:
    p = sp.Popen(['ros2','launch','phoenix_tailsitter_control','tailsitter_adrc_takeoff.launch.py',
                  'profile:=baro','headless:='+('true' if legacy else 'false'), 'airframe:='+airframe], env=env, stdout=stream, stderr=sp.STDOUT,
                 start_new_session=True)
    try:
        for _ in range(120):
            time.sleep(.3)
            text = log.read_text(errors='replace')
            if p.poll() is not None:
                raise RuntimeError(text[-800:])
            if 'Startup script returned successfully' in text and 'output_enabled=False' in text:
                break
        else:
            raise RuntimeError('GUI startup timeout')
        assert 'world: stars_ts, model: phoenixdrone_alpha_0' in text
        env['GZ_PARTITION'] = text.split('GZ_PARTITION=')[1].split(',')[0]
        scene = sp.check_output(['gz','service','-s','/world/stars_ts/scene/info',
                 '--reqtype','gz.msgs.Empty','--reptype','gz.msgs.Scene','--timeout','4000','--req',''],
                 env=env, timeout=8, text=True)
        assert 'airframe.dae' in scene
        services = sp.check_output(['gz','service','-l'],env=env,timeout=6,text=True)
        gui = [s for s in services.splitlines() if s.startswith('/gui/')]
        assert legacy or gui
        assert ('model.catia.sdf' if legacy else 'model.tailsitter.sdf') in text
        probe = sp.check_output(['ros2','run','phoenix_tailsitter_control','adrc_feedback_check',
                  '--ros-args','-p','duration_s:=10.0'],env=env,timeout=36,text=True)
        result=json.loads(probe)
        (here / f'probe_{airframe}.json').write_text(probe)
        rates = {k:v['received_hz'] for k,v in result['ideal_tick_replay'].items()}
        print('Verified CATIA and disabled output',airframe, gui[:3], rates)
        assert rates['vehicle_local_position'] > 95.
        for topic in ('vehicle_attitude','vehicle_angular_velocity'):
            assert (225. < rates[topic] < 260. if legacy else rates[topic] > 455.), rates
        assert 'Armed by' not in log.read_text(errors='replace')
    finally:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=16)
            except sp.TimeoutExpired:
                os.killpg(p.pid, signal.SIGTERM)
                p.wait(timeout=8)
        time.sleep(1)
        left = sp.run(['ps','--sid',str(p.pid),'-o','pid,comm'], capture_output=True, text=True)
        print('Remaining processes in launch session:',left.stdout.strip())
        assert not left.returncode == 0
