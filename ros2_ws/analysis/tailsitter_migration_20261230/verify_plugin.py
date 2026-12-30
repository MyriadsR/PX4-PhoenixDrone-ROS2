"""Compare the actual installed Gazebo .so with the external nominal Python plant."""
import io
import json
import os
from pathlib import Path
import shlex
import subprocess as sp
import sys
from tempfile import TemporaryDirectory

import numpy as np

here = Path(__file__).resolve().parent
ref = Path(os.environ.get('TS_REFERENCE','/home/zr/Tailsitter-control')).resolve()
sys.path.insert(0, str(ref))
from config import TailsitterConfig
from environment.aerodynamics import Aerodynamics
from main_sim import _actuator_gain, _advance_actuators


def exercise():
    cfg = TailsitterConfig()
    aero = Aerodynamics(cfg)
    ca,sa = np.cos(cfg.alpha_0), np.sin(cfg.alpha_0)
    rotation = np.array([[ca,0.,-sa],[0.,1.,0.],[sa,0.,ca]])
    period = .002
    gains = (_actuator_gain(cfg.motor_time_constant, None, period, 'motor'),
             _actuator_gain(cfg.servo_time_constant, None, period, 'servo'))
    rng = np.random.default_rng(52212)
    commands = rng.uniform([0,0,-cfg.delta_max,-cfg.delta_max],
                           [cfg.omega_max,cfg.omega_max,cfg.delta_max,cfg.delta_max],(40,4))
    commands[:3] = [[1885.,0., .65,-.65],[0.,1885.,-.65,.65],[0.,0.,0.,0.]]
    points = np.column_stack((rng.uniform(-12.,12.,(2000,3)),np.repeat(commands,50,axis=0)))
    stream = io.StringIO()
    np.savetxt(stream, points, fmt='%.17g')
    with TemporaryDirectory() as temp:
        exe = Path(temp)/'aero_check'
        flags=sp.check_output(['pkg-config','--cflags','--libs','gz-sim8','gz-plugin2-loader'],text=True)
        sp.run(['g++','-std=c++17','-O1','-o',exe,here/'check_plugin.cc',*shlex.split(flags)],check=True)
        library = here.parents[2]/'build/px4_sitl_default/src/modules/simulation/gz_plugins/libTailsitterAlphaAero.so'
        env = dict(os.environ, GZ_IP='127.0.0.1', GZ_PARTITION='check_alpha_plugin_'+str(os.getpid()))
        env['SDF_PATH']=str(here.parents[2]/'Tools/simulation/gz/models')
        path = Path(env['SDF_PATH'])/'phoenixdrone_alpha/model.tailsitter.sdf'
        expanded = sp.check_output(['gz','sdf','-p',path],env=env,text=True)
        model=Path(temp)/'expanded.sdf'
        model.write_text(expanded)
        raw = sp.check_output([exe,model,library],input=stream.getvalue(),text=True,env=env,timeout=18)
        actual = np.loadtxt(io.StringIO(raw))
    assert actual.shape == (len(points),8)
    rotors,flaps = np.zeros(2),np.zeros(2)
    expected = []
    for p in points:
        rotors, flaps = _advance_actuators(rotors,flaps,p[3:5],p[5:7],gains,period,cfg)
        force, moment, _ = aero.compute_forces_and_moments(p[:3],*rotors,*flaps)
        expected.append(np.r_[rotation@force,moment,flaps])
    maxima = np.max(abs(actual-np.asarray(expected)),axis=0)
    results = dict(cases=len(points), step_s=period, command_pairs=len(commands),
                   max_force_error_ts_N=maxima[:3].tolist(), max_moment_error_ts_Nm=maxima[3:6].tolist(),
                   max_flap_error_rad=maxima[6:].tolist())
    print(json.dumps(results,indent=2))
    np.testing.assert_allclose(actual,expected,atol=1e-9,rtol=1e-10)
    (here/'plugin_check.json').write_text(json.dumps(results,indent=2)+'\n')


if __name__ == '__main__':
    exercise()
