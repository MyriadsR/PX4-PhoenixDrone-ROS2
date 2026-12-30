"""Run the migrated ADRC inside the reference project's offline hardware-limits case.

The external checkout is imported read-only. Plant perturbations stay in this process.
Each command actually used by the simulated plant comes from the migrated controller.
The original controller sees the same inputs and returns its regular log diagnostics.
"""
import csv
import json
import os
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
REF = Path(os.environ.get('TS_REFERENCE', '/home/zr/Tailsitter-control')).resolve()
sys.path[:0] = [str(HERE.parents[1]/'src/phoenix_tailsitter_control'), str(REF)]
import main_sim
import benchmark_hardware_limits as benchmark
from phoenix_tailsitter_control.adrc_control import ADRCConfig, CascadedADRCController

original = main_sim.CascadedADRCController


class Compare(original):
    def __init__(self, cfg):
        self.candidate = CascadedADRCController(ADRCConfig(
            control_rate_hz=cfg.control_rate_hz,
            position_rate_hz=cfg.control_rate_hz/cfg.outer_loop_divider))
        super().__init__(cfg)

    def reset(self, pos0, vel0, omega0, init_d_acc=(0,0,0), init_d_m=(0,0,0)):
        super().reset(pos0, vel0, omega0, init_d_acc, init_d_m)
        self.candidate.reset(vel0, omega0, init_d_acc, init_d_m)
        self.first = True

    def step(self, *args):
        if self.first:
            # main_sim sets the initial hover trim explicitly after reset().
            self.candidate.u_act = self.u_act.copy()
            self.first = False
        speeds, angles, diag = super().step(*args)
        actual = self.candidate.step(*args)
        assert (actual.position_dt>0) == diag['alloc_info']['outer_updated']
        alloc = actual.allocation
        error = np.max(np.abs(np.r_[speeds-alloc.motor_speed_left_right,
                                   angles-alloc.flap_angle_left_right]))
        assert error < 1.e-8, error
        errors.append(float(error))
        return alloc.motor_speed_left_right.copy(), alloc.flap_angle_left_right.copy(), diag


if __name__ == '__main__':
    jobs = [job for job in benchmark.build_jobs() if job['suite']=='multirate' and
            job['case'] in ('100/200','100/400') and job['controller']=='adrc']
    assert len(jobs)==2
    with (REF/'results/HardwareLimits/hardware_freq_metrics.csv').open() as f:
        source = {r['case']:r for r in csv.DictReader(f) if r['suite']=='multirate'
                  and r['controller']=='adrc'}
    results = []
    main_sim.CascadedADRCController = Compare
    try:
        for job in jobs:
            errors = []
            row = benchmark.run_job(job)
            row['ticks'] = len(errors)
            row['max_command_difference'] = max(errors)
            row['pwm_hz'] = job['cfg'].plant_servo_pwm_hz
            row['vs_saved_rmse_m'] = float(row['rmse_m'])-float(source[row['case']]['rmse_m'])
            print(row,flush=True)
            results.append(row)
    finally:
        main_sim.CascadedADRCController = original
    (HERE/'hardware_replay.json').write_text(json.dumps(results,indent=2,default=float)+'\n')
