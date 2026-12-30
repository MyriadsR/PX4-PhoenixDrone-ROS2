"""Independent checks of the complete 4023 aircraft, geometry and PX4 scaling."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from phoenix_tailsitter_control.adrc_control import ADRCConfig, LegacyADRCConfig
from phoenix_tailsitter_control.adrc_allocator import PriorityControlAllocator
from phoenix_tailsitter_control.alpha_allocator import AlphaTheoryAllocator
from phoenix_tailsitter_control.config import TailsitterConfig

ROOT = Path(__file__).resolve().parents[4]
GZ = ROOT / 'Tools/simulation/gz'
FOLDER = GZ / 'models/phoenixdrone_alpha'
SDF = FOLDER / 'model.tailsitter.sdf'


def transform(element):
    x, y, z, r, p, a = np.fromstring(element.findtext('pose', '0 0 0 0 0 0'), sep=' ')
    cr, cp, ca = np.cos([r, p, a])
    sr, sp, sa = np.sin([r, p, a])
    t = np.eye(4)
    t[:3, 3] = [x, y, z]
    t[:3, :3] = [[ca*cp, ca*sp*sr-sa*cr, ca*sp*cr+sa*sr],
                  [sa*cp, sa*sp*sr+ca*cr, sa*sp*cr-ca*sr],
                  [-sp, cp*sr, cp*cr]]
    return t


def test_complete_mass_cg_inertia_not_just_base_link():
    model = ET.parse(SDF).find('model')
    links = [(transform(link), link) for link in model.findall('link')]
    for include in model.findall('include'):
        part = GZ / 'models' / include.findtext('uri').removeprefix('model://')
        for link in ET.parse(part / 'model.sdf').findall('model/link'):
            links.append((transform(include) @ transform(link), link))
    mass = 0.
    cg = np.zeros(3)
    parts = []
    for t, link in links:
        inertial = link.find('inertial')
        m = float(inertial.findtext('mass'))
        pose = t @ transform(inertial)
        pos, rot = pose[:3, 3], pose[:3, :3]
        inertia = np.array([[float(inertial.findtext('inertia/i'+''.join(sorted([i,j]))))
                             for j in 'xyz'] for i in 'xyz'])
        vals = np.linalg.eigvalsh(inertia)
        assert m > 0 and vals[0] > 0 and vals[-1] <= sum(vals[:2])
        mass += m
        cg += pos*m
        parts.append((m,pos,rot @ inertia @ rot.T))
    cg /= mass
    J = np.zeros((3,3))
    for m, pos, tensor in parts:
        r = pos - cg
        J += tensor + m*((r@r)*np.eye(3)-np.outer(r,r))
    assert mass == pytest.approx(1.257, abs=1e-12)
    np.testing.assert_allclose(cg,[0.,0.,.2439581],atol=1e-10)
    np.testing.assert_allclose(cg,transform(model.find("link[@name='base_link']"))[:3,3],atol=1e-10)
    np.testing.assert_allclose(J, [[.03886,0,.00025],[0,.01182,0],[.00025,0,.02741]], atol=1e-12)
    arr = ADRCConfig()
    assert arr.inertia_px4[0,2] == pytest.approx(-.00025)
    ts_from_gz = np.array([[0.,0.,1.],[0.,-1.,0.],[1.,0.,0.]])
    np.testing.assert_allclose(ts_from_gz @ J @ ts_from_gz.T, arr.inertia_ts, atol=1e-12)


def test_new_default_retains_cad_mesh_placements_and_uses_hinged_collisions():
    assert (FOLDER / 'model.sdf').resolve() == SDF
    new = ET.parse(SDF).find('model')
    old = ET.parse(FOLDER / 'model.catia.sdf').find('model')
    assert not new.findall("plugin[@name='phoenix::PhoenixVisuals']")
    def visuals(model):
        return {v.findtext('geometry/mesh/uri'):transform(link) @ transform(v)
                for link in model.findall('link') for v in link.findall('visual')}
    a,b = visuals(new),visuals(old)
    assert len(a)==5 and a.keys()==b.keys()
    for k in a:
        expected=b[k].copy()
        expected[2,3]-=.170
        np.testing.assert_allclose(a[k], expected, atol=1.e-10)
    for joint in new.findall("joint[@type='revolute']"):
        link = new.find("link[@name='%s']" % joint.findtext('child'))
        assert link.find('visual') is not None and link.find('collision') is not None
        np.testing.assert_allclose(transform(joint),np.eye(4))
        if 'elevon' in joint.get('name'):
            assert float(joint.findtext('axis/limit/upper')) == .65
            assert float(joint.findtext('axis/limit/lower')) == -.65
        else:
            assert abs(transform(link)[1,3]) == pytest.approx(.173)
            assert float(link.findtext('collision/geometry/cylinder/radius')) == .0889


def test_ground_contacts_are_only_the_two_short_support_pads():
    m = ET.parse(SDF).find('model')
    hits = set()
    for link in m.findall('link'):
        for part in link.findall('collision'):
            t = transform(link) @ transform(part)
            geo = part.find('geometry')
            if geo.find('box') is not None:
                size = np.fromstring(geo.findtext('box/size'),sep=' ')
                assert size[1] == pytest.approx(.010)
                bottom = t[2,3] - abs(t[2,:3]) @ size/2
            elif geo.find('mesh') is not None:
                mesh = GZ / 'models' / geo.findtext('mesh/uri').removeprefix('model://')
                lines = mesh.read_text().splitlines()
                vertices = np.array([np.fromstring(s[2:],sep=' ') for s in lines if s.startswith('v ')])
                faces = [s for s in lines if s.startswith('f ')]
                assert len(faces)==sum(s.startswith('vn ') for s in lines)>0
                assert all(f.count('//')==3 for f in faces)  # DART rejects missing normals
                bottom = np.min(vertices @ t[2,:3]+t[2,3])
            else:
                bottom = t[2,3]-float(geo.findtext('cylinder/length'))/2
            assert bottom >= -1e-8
            if bottom < .0001:
                hits.add(part.get('name'))
    assert hits == {'dorsal_foot','ventral_foot'}


def test_plant_and_controller_have_matching_parameters():
    cfg = ADRCConfig()
    model = ET.parse(SDF).find('model')
    aero = model.find("plugin[@name='phoenix::TailsitterAlphaAero']")
    expected = {
        'alpha_0':cfg.alpha_zero_lift_rad, 'alpha_T':cfg.alpha_thrust_installation_rad,
        'c_T':cfg.motor_thrust_coefficient, 'c_mu':cfg.alpha_motor_torque_coefficient,
        'c_mu_T':cfg.alpha_c_mu_t, 'c_DV':cfg.alpha_c_dv, 'c_LV':cfg.alpha_c_lv,
        'c_LT':cfg.alpha_c_lt, 'c_DT':cfg.alpha_c_dt, 'l_Ty':cfg.alpha_motor_arm_y,
        'c_LV_delta':cfg.alpha_c_lv_delta, 'c_LT_delta':cfg.alpha_c_lt_delta,
        'l_dy':cfg.alpha_flap_arm_y, 'l_dx':cfg.alpha_flap_arm_x,
        'max_motor_speed':cfg.motor_speed_max, 'motor_time_constant':cfg.motor_time_constant_up,
        'servo_time_constant':cfg.servo_time_constant, 'servo_rate_limit':cfg.servo_rate_limit_rad_s,
        'left_flap_limit':cfg.left_flap_limit, 'right_flap_limit':cfg.right_flap_limit,
    }
    for key, value in expected.items():
        assert float(aero.findtext(key)) == pytest.approx(value, rel=1e-10, abs=1e-15), key
    assert aero.findtext('aero_reference') == '0 0 0'
    assert aero.findtext('exact_actuator_response') == 'true'
    world = ET.parse(FOLDER / 'worlds/stars_ts.sdf')
    assert float(world.findtext('world/gravity').split()[-1]) == -cfg.gravity
    rotors = model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    assert len(rotors)==2
    for rotor in rotors:
        assert float(rotor.findtext('maxRotVelocity')) == cfg.motor_speed_max
        assert float(rotor.findtext('motorConstant')) == float(rotor.findtext('momentConstant')) == 0.
        assert float(rotor.findtext('timeConstantUp')) == cfg.motor_time_constant_up
        assert float(rotor.findtext('timeConstantDown')) == cfg.motor_time_constant_down
        side = 'left' if rotor.findtext('motorNumber')=='0' else 'right'
        assert rotor.findtext('jointName') == aero.findtext(side+'_motor_joint_name')


def test_calibrated_command_ranges_and_legacy_scaling():
    cfg = ADRCConfig()
    assert cfg.mass == TailsitterConfig().mass == 1.257
    assert LegacyADRCConfig().mass == .7
    assert (LegacyADRCConfig().control_rate_hz, LegacyADRCConfig().motor_speed_max) == (200.,2500.)
    for allocator in (PriorityControlAllocator(cfg), AlphaTheoryAllocator(TailsitterConfig())):
        u = allocator.allocate(50., [0.,-20.,0.], np.zeros(3))
        motors, servos = allocator.to_px4_controls(u)
        np.testing.assert_allclose(u.motor_speed_left_right,1885.)
        np.testing.assert_allclose(u.flap_angle_left_right,.65)
        np.testing.assert_allclose(motors,1.)
        np.testing.assert_allclose(servos,-1.)
