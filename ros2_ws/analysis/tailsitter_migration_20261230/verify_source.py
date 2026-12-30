"""Read-only comparison against the user's Tailsitter-control checkout."""
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

here = Path(__file__).resolve().parent
reference = Path(os.environ.get('TS_REFERENCE', '/home/zr/Tailsitter-control')).resolve()
sys.path[:0] = [str(here.parents[1]/'src/phoenix_tailsitter_control'), str(reference)]
from config import TailsitterConfig as Reference
from environment.aerodynamics import Aerodynamics
from controller.adrc_ctrl import CascadedADRCController as Original
from controller.actuator_ctrl import ControlAllocator
from phoenix_tailsitter_control.adrc_control import ADRCConfig, CascadedADRCController
from phoenix_tailsitter_control.alpha_aerodynamics import AlphaAerodynamics
from phoenix_tailsitter_control.alpha_allocator import AlphaTheoryAllocator
from phoenix_tailsitter_control.math_utils import quaternion_to_matrix


def check():
    source, local = Reference(), ADRCConfig()
    names = {
        'mass':'mass', 'gravity':'g', 'air_density':'rho', 'inertia_ts':'inertia_matrix',
        'motor_thrust_coefficient':'c_T', 'alpha_motor_torque_coefficient':'c_mu',
        'alpha_c_mu_t':'c_mu_T', 'alpha_zero_lift_rad':'alpha_0',
        'alpha_thrust_installation_rad':'alpha_T', 'alpha_motor_arm_y':'l_Ty',
        'motor_arm_y':'l_Ty', 'alpha_flap_arm_x':'l_dx', 'alpha_flap_arm_y':'l_dy',
        'motor_speed_min':'omega_min', 'motor_speed_max':'omega_max',
        'motor_time_constant_up':'motor_time_constant', 'motor_time_constant_down':'motor_time_constant',
        'left_flap_limit':'delta_max', 'right_flap_limit':'delta_max',
        'servo_rate_limit_rad_s':'servo_rate_max', 'servo_time_constant':'servo_time_constant',
        'alpha_c_lv':'c_LV', 'alpha_c_dv':'c_DV', 'alpha_c_lt':'c_LT', 'alpha_c_dt':'c_DT',
        'alpha_c_lv_delta':'c_LV_delta', 'alpha_c_lt_delta':'c_LT_delta',
        'indi_lpf_cutoff_hz':'indi_lpf_cutoff_hz','linear_indi_lpf_cutoff_hz':'indi_lpf_cutoff_hz',
        'diff_thrust_max_fraction':'diff_thrust_max_fraction', 'flap_hpf_cutoff_hz':'flap_hpf_cutoff_hz',
        'adrc_att_omega_c':'adrc_att_omega_c', 'adrc_att_omega_o':'adrc_att_omega_o',
        'adrc_pos_omega_c':'adrc_pos_omega_c', 'adrc_pos_omega_o':'adrc_pos_omega_o',
        'f_z_up_min':'f_z_up_min', 'thrust_min_slip':'thrust_min_slip', 'tilt_max_deg':'tilt_max_deg',
    }
    for ours, theirs in names.items():
        np.testing.assert_allclose(getattr(local, ours), getattr(source, theirs), rtol=1e-13, atol=1e-14)
    for field, key, axes in [('attitude_gain','k_xi',('roll','pitch','yaw')),
                             ('rate_gain','k_omega',('roll','pitch','yaw')),
                             ('position_gain','kx','xyz'),('velocity_gain','kv','xyz'),
                             ('linear_acceleration_gain','ka','xyz')]:
        for prefix in ('','tracking_','trajectory_hover_'):
            name = prefix+field
            if hasattr(local, name):
                np.testing.assert_allclose(getattr(local,name), [getattr(source,key+'_'+a) for a in axes])
    # Reproduce source benchmark_hardware_limits.py's 100/400 Hz case.
    assert local.position_rate_hz == 100. and local.control_rate_hz == 400.
    assert source.adrc_pos_leso_order == 2
    source.control_rate_hz = 400.
    source.outer_loop_divider = 4
    old, new = Original(source), CascadedADRCController(local)
    ref_aero, aero = Aerodynamics(source), AlphaAerodynamics(local)
    ref_indi, indi = ControlAllocator(source), AlphaTheoryAllocator(local)
    rng = np.random.default_rng(20261230)
    errors = {}

    def compare(key, a, b):
        e = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
        assert np.isfinite(e)
        errors[key] = max(errors.get(key, 0.), e)

    for _ in range(1000):
        v = rng.uniform(-12.,12.,3)
        w = rng.uniform(0, source.omega_max, 2)
        f = rng.uniform(-source.delta_max,source.delta_max,2)
        result = aero.compute(v,w,f)
        ref = ref_aero.compute_forces_and_moments(v,*w,*f)
        compare('alpha_force_N', result.force_alpha, ref[0])
        compare('moment_Nm', result.moment_body_ts, ref[1])
        compare('flap_force_N', result.flap_force_alpha, ref[2])
        collective = rng.uniform(1.,35.)
        moment = rng.uniform(-1.2,1.2,3)
        w0, f0 = ref_indi.allocate_controls(collective,moment,v)
        u = indi.allocate(collective,moment,v)
        compare('indi_speed_rad_s', u.motor_speed_left_right, w0)
        compare('indi_flaps_rad', u.flap_angle_left_right, f0)
        w1, f1, m1, _ = old.allocator.allocate_controls(collective,moment,v)
        output = new.allocator.allocate(collective,moment,v)
        compare('adrc_allocate_speed_rad_s', output.motor_speed_left_right, w1)
        compare('adrc_allocate_flaps_rad', output.flap_angle_left_right, f1)
        compare('adrc_allocate_moment_Nm', output.achieved_moment_ts, m1)

    for i in range(1600):
        t = i / 400.
        xyz = np.array([.09*np.sin(t), .12*np.cos(.8*t), -.6*t])
        vel = np.array([.09*np.cos(t), -.096*np.sin(.8*t), -.6])
        quat = np.array([1.,.05*np.cos(t),1.+.08*np.sin(t),.06*np.sin(1.3*t)])
        omega = np.array([.3*np.sin(2*t),.18*np.cos(3*t),.2*np.sin(t)])
        if not i:
            new.reset(vel,omega)
            old.reset(xyz,vel,omega)
        args = (xyz,vel,quat,omega, xyz+[.02,-.05,-.15], vel+[.02,.01,-.1],
                [.02,.01,.1*np.cos(t)], .06*np.sin(t))
        w,f,diag = old.step(*args)
        out = new.step(*args)
        assert diag['alloc_info']['outer_updated'] == (out.position_dt > 0.)
        compare('adrc_step_thrust_N',out.requested_thrust,diag['T_d'])
        compare('adrc_step_attitude_matrix',quaternion_to_matrix(out.desired_attitude_ts),diag['R_d'])
        compare('adrc_step_moment_Nm',out.requested_moment_ts,diag['m_d'])
        compare('adrc_step_speed_rad_s',out.allocation.motor_speed_left_right,w)
        compare('adrc_step_flaps_rad',out.allocation.flap_angle_left_right,f)
        compare('adrc_step_leso_accel_m_s2',out.disturbance_acceleration_ned,diag['d_acc_est'])
        compare('adrc_step_leso_moment_Nm',out.disturbance_moment_ts,diag['d_moment_est'])

    data = dict(source=str(reference), commit=subprocess.check_output(
        ['git','-C',str(reference),'rev-parse','HEAD'],text=True).strip(), settings=names,
        plant_cases=1000, allocator_cases=1000, ticks=1600, inner_hz=400, outer_hz=100,
        maximum_absolute_errors=errors)
    print(json.dumps(errors,indent=2))
    assert max(errors.values()) < 1e-8
    (here/'source_check.json').write_text(json.dumps(data,indent=2)+'\n')


if __name__=='__main__':
    check()
