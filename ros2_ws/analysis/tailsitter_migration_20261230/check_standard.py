"""Smoke-test the standard PX4 4023 world/model startup in a disposable rootfs."""
import os
from pathlib import Path
import shutil
import signal
import subprocess as sp
from tempfile import TemporaryDirectory
import time

here = Path(__file__).resolve().parent
build = here.parents[2]/'build/px4_sitl_default'
models = here.parents[2]/'Tools/simulation/gz/models'
assert (models/'phoenixdrone_alpha/model.sdf').resolve().name=='model.tailsitter.sdf'
for name in ('px4','MicroXRCEAgent'):
    if sp.run(['pgrep','-x',name],stdout=sp.DEVNULL).returncode == 0:
        raise SystemExit('There is another simulator or agent')
env = {k:v for k,v in os.environ.items() if not k.startswith(('PX4_', 'GZ_SIM_'))}
env.update(GZ_PARTITION='alpha_startup_'+str(os.getpid()),GZ_IP='127.0.0.1',HEADLESS='1',
           PX4_SIM_MODEL='gz_phoenixdrone_alpha',PX4_UXRCE_DDS_PORT='19184')
log = here/'standard.log'
with TemporaryDirectory(prefix='alpha_smoke_',dir=build/'rootfs') as tmp, log.open('w') as stream:
    rootfs = Path(tmp)
    for f in ('parameters.bson','parameters_backup.bson','gz_env.sh'):
        if (build/'rootfs'/f).exists():
            shutil.copy2(build/'rootfs'/f,rootfs/f)
    p = sp.Popen([build/'bin/px4','-d','-w',rootfs,build/'etc'],cwd=rootfs,env=env,
                 stdout=stream,stderr=sp.STDOUT,start_new_session=True)
    try:
        for _ in range(190):
            text = log.read_text(errors='replace')
            if p.poll() is not None:
                raise RuntimeError(text[-900:])
            if 'Startup script returned successfully' in text:
                break
            time.sleep(.2)
        else:
            raise RuntimeError(text[-900:])
        assert 'SYS_AUTOSTART=4023' in text
        assert str(models/'phoenixdrone_alpha/worlds/stars_ts.sdf') in text
        assert 'world: stars_ts, model: phoenixdrone_alpha_0' in text
        assert 'ignored!' not in text and '[Err]' not in text and 'Armed by' not in text
        for key,value in [('SIM_GZ_EC_MAX1',1885),('SIM_GZ_SV_MAXA1',-37.2423)]:
            raw=sp.check_output([build/'bin/px4-param','show','-q',key],cwd=rootfs,env=env,text=True)
            assert abs(float(raw.strip().splitlines()[-1])-value)<.0001
        scene=sp.check_output(['gz','service','-s','/world/stars_ts/scene/info',
             '--reqtype','gz.msgs.Empty','--reptype','gz.msgs.Scene','--timeout','4000',
             '--req',''],env=env,text=True,timeout=8)
        assert 'airframe.dae' in scene and 'prop_R.dae' in scene
        print('Standard 4023 world, SDF, PX4 scaling and CATIA verified.')
    finally:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=12)
            except sp.TimeoutExpired:
                os.killpg(p.pid,signal.SIGTERM)
                p.wait(timeout=8)
        time.sleep(.5)
        left = sp.run(['ps','--sid',str(p.pid),'-o','pid,comm'], capture_output=True,text=True)
        if left.returncode==0:
            os.killpg(p.pid,signal.SIGINT)
            time.sleep(2)
        assert sp.run(['ps','--sid',str(p.pid),'-o','pid,comm'],stdout=sp.DEVNULL).returncode != 0
