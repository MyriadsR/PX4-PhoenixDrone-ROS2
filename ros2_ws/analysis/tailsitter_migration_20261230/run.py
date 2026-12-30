"""Launch installed ROS 2 profiles and record the isolated local Gazebo SITL."""
from pathlib import Path
import json,os,re,shutil,signal,subprocess as sp,sys,time
from pyulog import ULog
here=Path(__file__).resolve().parent
build=here.parents[2]/'build/px4_sitl_default'
gz=shutil.which('gz')

def run(label):
    if not __debug__ or not re.fullmatch(r'(baro|baseline|legacy|inner200)_[0-9]+(_[a-zA-Z0-9]+)*', label):
        raise SystemExit('Expected baro_ID, baseline_ID, inner200_ID or legacy_ID with an optional suffix')
    profile,idx,*_=label.split('_')
    legacy = profile == 'legacy'
    slow = profile == 'inner200'
    if legacy or slow:
        profile = 'baro'
    inner = 200 if legacy or slow else 400
    assert profile in ['baseline','baro']
    expected=(1,3.5,'quintic') if profile=='baseline' else (0,0.1,'early_lift')
    seed=52210+int(idx)
    for exe in ('px4','MicroXRCEAgent','adrc_tailsitter'):
        if not sp.run(['pgrep','-x',exe],stdout=sp.DEVNULL).returncode:
            raise SystemExit(f'Existing {exe} detected')
    dest=here/label
    dest.mkdir()
    env=dict(os.environ, ROS_DOMAIN_ID='84',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
             GZ_IP='127.0.0.1',GZ_PARTITION='ts_calibrated_20261230_'+label,
             ROS_LOG_DIR=str(dest/'ros_logs'),PX4_UXRCE_DDS_PORT='19184',RCUTILS_COLORIZED_OUTPUT='0')
    for key in list(env):
        if key.startswith(('PX4_PARAM_','PX4_GZ_')) or key in ('PX4_SIM_MODEL','PX4_SYS_AUTOSTART','PX4_SIM_SPEED_FACTOR'):
            del env[key]
    args=['ros2','launch','phoenix_tailsitter_control','tailsitter_adrc_takeoff.launch.py',
          'output_enabled:=true','headless:=true',f'seed:={seed}']
    if profile!='baseline' or idx!='02':args+=['profile:='+profile]
    if legacy: args += ['airframe:=legacy']
    if slow: args += ['attitude_rate_hz:=200']
    print('START',label,time.strftime('%T'),args,flush=True)
    log=dest/'launch.log'
    with log.open('w') as fd:
        proc=sp.Popen(args,cwd=here,env=env,stdout=fd,stderr=sp.STDOUT,start_new_session=True)
        try:
            for i in range(130):
                time.sleep(.3)
                s=log.read_text(errors='replace')
                if proc.poll() is not None or 'Traceback (' in s:raise RuntimeError(s[-1500:])
                if 'Startup script returned successfully' in s and f'ADRC attitude {inner} Hz, position 100 Hz' in s:break
            else: raise RuntimeError('PX4 startup timeout: '+s[-1400:])
            assert 'ignored!' not in s and 'ODE INTERNAL ERROR' not in s and '[Err]' not in s
            assert f'profile={profile},' in s and 'takeoff_curve='+expected[2] in s
            assert 'world: stars_ts, model: phoenixdrone_alpha_0' in s and 'SYS_AUTOSTART=4023' in s
            assert f'seed={seed},' in s
            gzpid=int(re.search(r'gazebo-\d+\]: process started with pid \[(\d+)\]',s).group(1))
            assert f'--seed {seed}' in Path(f'/proc/{gzpid}/cmdline').read_bytes().replace(b'\0',b' ').decode()
            pid=int(sp.check_output(['pgrep','-x','px4']).decode().strip())
            fs=Path(f'/proc/{pid}/cwd').resolve()
            assert fs.parent==build/'rootfs' and fs.name.startswith('adrc-'+profile+'-')
            assert Path(f'/proc/{pid}/exe').resolve()==build/'bin/px4'
            assert os.getsid(pid)==proc.pid
            expected_sdf='model.catia.sdf' if legacy else 'model.tailsitter.sdf'
            model_path=(fs/'models/phoenixdrone_alpha/model.sdf').resolve()
            assert model_path.name==expected_sdf
            env['TEST_PX4_PID']=str(pid)
            scene=sp.check_output([gz,'service','-s','/world/stars_ts/scene/info','--reqtype','gz.msgs.Empty','--reptype','gz.msgs.Scene','--timeout','4000','--req',''],env=env,timeout=8,text=True)
            assert 'airframe.dae' in scene
            for mesh in ('prop_L','prop_R','elevon_left','elevon_right'):
                assert mesh+'.dae' in scene
            (dest/'scene.txt').write_text(scene)
            def param(k):return float(sp.check_output([build/'bin/px4-param','show','-q',k],env=env,cwd=fs,text=True).strip().splitlines()[-1])
            ref,noise=param('EKF2_HGT_REF'),param('EKF2_BARO_NOISE')
            assert ref==expected[0] and abs(noise-expected[1])<1e-5,(ref,noise)
            values={key:param(key) for key in ('SIM_GZ_EC_MAX1','SIM_GZ_EC_MAX2',
                    'SIM_GZ_SV_MINA1','SIM_GZ_SV_MINA2','SIM_GZ_SV_MAXA1','SIM_GZ_SV_MAXA2',
                    'CA_ROTOR0_PY','CA_ROTOR1_PY','CA_ROTOR0_KM','CA_ROTOR1_KM',
                    'IMU_INTEG_RATE','IMU_GYRO_RATEMAX')}
            for i in (1,2):
                assert values['SIM_GZ_EC_MAX'+str(i)]==(2500 if legacy else 1885), values
                deg=57.2957795 if legacy else 37.24225668
                assert abs(values['SIM_GZ_SV_MINA'+str(i)]-deg)<1e-4,values
                assert abs(values['SIM_GZ_SV_MAXA'+str(i)]+deg)<1e-4,values
            if not legacy:
                assert values['IMU_INTEG_RATE']==values['IMU_GYRO_RATEMAX']==500,values
            info=dict(airframe='legacy' if legacy else 'tailsitter', model_path=str(model_path),
                      live_parameters=values,inner_hz=inner,outer_hz=100,profile=profile,seed=seed,px4_rootfs=str(fs),launch=args,curve=expected[2],
                      live_EKF2_HGT_REF=ref,live_EKF2_BARO_NOISE=noise)
            (dest/'run.json').write_text(json.dumps(info,indent=2)+'\n')
            print('VERIFIED',fs,ref,noise,flush=True)
            with (dest/'capture.log').open('w') as rec:
                result=sp.run([sys.executable,'-u',here/'measure.py',dest],env=env,cwd=fs,stdout=rec,stderr=sp.STDOUT,timeout=75+int(env.get('TEST_DURATION_S','30')))
            print((dest/'capture.log').read_text()[-330:],flush=True)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=14)
                except sp.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=8)
            time.sleep(1.)
    assert not Path(f'/proc/{gzpid}').exists(), 'Gazebo still running after launch shutdown'
    ulg,=fs.glob('log/*/*.ulg')
    shutil.copy2(ulg,dest/'flight.ulg')
    u=ULog(str(ulg),['vehicle_status'])
    for key,v in values.items():
        assert abs(u.initial_parameters[key]-v)<1e-4, key
    assert int(u.initial_parameters['EKF2_HGT_REF'])==expected[0]
    assert abs(u.initial_parameters['EKF2_BARO_NOISE']-expected[1])<1.e-5
    print('STOP',label,time.strftime('%T'), 'result',result.returncode,flush=True)
    return result.returncode

if __name__=='__main__':
    if len(sys.argv) < 2:
        raise SystemExit('Usage: bash run.sh baro_07 inner200_07 legacy_07')
    failed = [label for label in sys.argv[1:] if run(label) != 0]
    if failed:
        raise SystemExit('Incomplete runs, retained for analysis: '+', '.join(failed))
