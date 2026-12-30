#!/usr/bin/env python3
"""Build the Alpha 4023 SDF and collision hulls from the five installed CATIA DAEs.

Run from the source tree. NumPy and SciPy are needed only for regeneration.
The visual-only model.catia.sdf is also the immutable sensor and joint template.
"""
import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))
from phoenix_tailsitter_control.config import TailsitterConfig  # noqa: E402
from phoenix_tailsitter_control.frames import C_PX4_TS  # noqa: E402

GZ = PACKAGE.parents[2] / 'Tools/simulation/gz'
SOURCE = GZ / 'models/phoenixdrone_alpha'
# All CAD geometry was exported relative to a point 30 mm above the feet.
CAD_Z = 0.030
NOSE_TO_CG = 0.198  # reference station used in config.py for l_dx
MODEL_URI = 'model://phoenixdrone_alpha/'
CONFIG = TailsitterConfig()


def numbers(values):
    return ' '.join(f'{x:.14g}' if abs(x) > 1e-15 else '0' for x in values)


def pose(node, xyz, rpy=(0., 0., 0.)):
    child = node.find('pose')
    if child is None:
        child = ET.SubElement(node, 'pose')
    child.text = numbers([*xyz, *rpy])


def parts(filename):
    root = ET.parse(SOURCE / 'meshes' / filename)
    assert float(root.find('.//{*}unit').get('meter')) == 1.
    for mesh in root.iterfind('.//{*}geometry'):
        points = mesh.find('.//{*}float_array')
        yield mesh.get('id').removesuffix('-geo'), np.fromstring(
            points.text, sep=' ').reshape(-1, 3)


def collision(link, name, offset=(0., 0., 0.), rpy=(0., 0., 0.)):
    part = ET.SubElement(link, 'collision', name=name)
    pose(part, offset, rpy)
    return ET.SubElement(part, 'geometry')


def box(link, name, offset, size, pitch=0.):
    geometry = collision(link, name, offset, (0., pitch, 0.))
    ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = numbers(size)


def hull(folder, link, name, vertices, offset=(0., 0., 0.)):
    """Retain extremal points and refine until plane error is at most 1.25 mm."""
    points = np.unique(vertices, axis=0)
    points = points[ConvexHull(points).vertices]
    chosen = sorted(set([*points.argmin(0), *points.argmax(0)]))
    while True:
        verts = points[chosen]
        shape = ConvexHull(verts)
        planes = shape.equations
        error = np.max(points @ planes[:, :3].T + planes[:, 3], axis=1)
        if error.max() <= .00125:
            break
        chosen.append(int(error.argmax()))
    # OBJ winding must be outward, independent of Qhull's simplex ordering.
    lines = ['# CATIA convex collision proxy, metres']
    lines.extend('v ' + numbers(v) for v in verts)
    # DART requires normals for every OBJ vertex. Separate face normals
    # preserve the sharp edges of each support point approximation.
    lines.extend('vn ' + numbers(n) for n in shape.equations[:, :3])
    for index, (face, normal) in enumerate(zip(shape.simplices, shape.equations[:, :3]), 1):
        a, b, c = verts[face]
        if np.cross(b-a, c-a) @ normal < 0:
            face = face[::-1]
        lines.append('f ' + ' '.join(f'{i+1}//{index}' for i in face))
    (folder / (name+'.obj')).write_text('\n'.join(lines)+'\n')
    mesh = ET.SubElement(collision(link, name, offset), 'mesh')
    ET.SubElement(mesh, 'uri').text = MODEL_URI + 'collisions/' + name + '.obj'


def fixed_collisions(folder, body, cad, offset):
    for name, points in cad.items():
        if name in ('cad_14', 'cad_15'):
            # Use the two measured contact patches, not a hull bridging them.
            foot = points[points[:, 2] < -.02999]
            low, high = foot.min(0), foot.max(0)
            centre = (high + low)/2
            label = 'dorsal' if centre[0] < 0 else 'ventral'
            box(body, label + '_foot', offset + [centre[0], 0, -.028],
                [high[0]-low[0], high[1]-low[1], .004])
            # End this hull above the floor to leave contact to the planar pads.
            leg = points.copy()
            leg[:, 2] = np.maximum(leg[:, 2], -.027)
            hull(folder, body, label + '_support', leg, offset)
        elif name in ('cad_06', 'cad_07'):
            # The trailing inboard wing and the hinge cutout are concave.
            hull(folder, body, name+'_root', points[np.abs(points[:, 1]) <= .12501], offset)
            hull(folder, body, name, points[points[:, 2] >= .110], offset)
        elif name.startswith('motor_'):
            cylinder = ET.SubElement(collision(body, name, offset +
                                     (points.min(0) + points.max(0))/2), 'cylinder')
            ET.SubElement(cylinder, 'length').text = '0.024'
            ET.SubElement(cylinder, 'radius').text = '0.01692'
        else:
            hull(folder, body, name, points, offset)


def assign_inertial(link, mass, centre, inertia):
    # Check positive principal moments and the inertia triangle inequality.
    principal = np.linalg.eigvalsh(inertia)
    assert principal[0] > 0 and principal[2] <= principal[:2].sum() and mass > 0
    node = link.find('inertial')
    pose(node, centre)
    node.find('mass').text = numbers([mass])
    for i, j in zip(*np.triu_indices(3)):
        node.find('inertia/i'+'xyz'[i]+'xyz'[j]).text = numbers([inertia[i, j]])


def parallel_axis(mass, relative):
    return mass * (np.dot(relative, relative)*np.eye(3) - np.outer(relative, relative))


def generate(dest):
    cfg = CONFIG
    folder = dest / 'collisions'
    folder.mkdir(parents=True, exist_ok=True)
    cad = dict(parts('airframe.dae'))
    cg = np.array([0., 0., CAD_Z + cad['cad_03'][:, 2].max() - NOSE_TO_CG])
    offset = np.array([0., 0., CAD_Z]) - cg
    tree = ET.parse(SOURCE / 'model.catia.sdf')
    root = tree.getroot()
    model = root.find('model')
    model.insert(0, ET.Comment(' Generated by generate_tailsitter_model.py. Model origin is on the support plane. '))
    body = model.find("link[@name='base_link']")
    pose(body, cg)
    pose(body.find("visual[@name='base_link_visual']"), offset)
    pose(body.find("sensor[@name='imu_sensor']"), np.zeros(3))
    body.remove(body.find('collision'))
    fixed_collisions(folder, body, cad, offset)
    # No separate dummy IMU mass. The nominal sensors measure the CG. Preserve
    # the actual airspeed sensor link, mounted in the nose, and its real inertia.
    for path in ("link[@name='phoenixdrone/imu_link']", "joint[@name='phoenixdrone/imu_joint']",
                 "plugin[@name='phoenix::PhoenixVisuals']"):
        model.remove(model.find(path))
    air = ET.parse(GZ / 'models/airspeed/model.sdf').find('model/link/inertial')
    air_pos = np.array([0., 0., .370])
    pose(model.find('include'), air_pos, (0., -np.pi/2, 0.))
    air_I = np.diag([float(air.findtext('inertia/i'+i+i)) for i in 'zyx'])
    children = [(float(air.findtext('mass')), air_pos-cg, air_I)]
    for name in ('rotor_left', 'rotor_right', 'left_elevon', 'right_elevon'):
        link = model.find(f"link[@name='{name}']")
        visual = body.find(f"visual[@name='{name}_visual']")
        xyzrpy = np.fromstring(visual.findtext('pose'), sep=' ')
        xyz = xyzrpy[:3] + [0, 0, CAD_Z]
        rpy = xyzrpy[3:]
        pose(link, xyz, rpy)
        body.remove(visual)
        visual.remove(visual.find('pose'))
        link.append(visual)
        # The link frame now sits on the actual CAD joint. Both the visual
        # and collision rotate about it without a secondary visual plugin.
        if name.startswith('rotor'):
            assert np.isclose(abs(xyz[1]), cfg.alpha_motor_arm_y)
            cylinder = link.find('collision/geometry/cylinder')
            radius = .0889
            length = .0117
            cylinder.find('radius').text = str(radius)
            cylinder.find('length').text = str(length)
            mass = .005
            transverse = mass * (3*radius**2 + length**2)/12
            inertia = np.diag([transverse, transverse, mass*radius**2/2])
        else:
            joint = model.find(f"joint[@name='{name}_joint']")
            joint.remove(joint.find('pose'))
            joint.find('axis/limit/lower').text = str(-cfg.left_flap_limit)
            joint.find('axis/limit/upper').text = str(cfg.left_flap_limit)
            joint.find('axis/dynamics/damping').text = '0'
            filename = visual.findtext('geometry/mesh/uri').split('/')[-1]
            _, vertices = next(parts(filename))
            hull(folder, link, name, vertices)
            # Small hinge carriers; strip inertia is included in aircraft J.
            mass = .001
            inertia = np.diag([4.81e-6, .08e-6, 4.81e-6])
        assign_inertial(link, mass, np.zeros(3), inertia)
        R = Rotation.from_euler('xyz', rpy).as_matrix()
        children.append((mass, xyz-cg, R @ inertia @ R.T))

    # config.py specifies assembled mass/inertia, not the fuselage alone.
    # Solve the first moments and subtract the carriers' parallel-axis terms.
    base_mass = cfg.mass - sum(m for m, _, _ in children)
    base_cg = -sum(m*r for m, r, _ in children) / base_mass
    R_gz_ts = np.diag([1., -1., -1.]) @ C_PX4_TS
    total_I = R_gz_ts @ cfg.inertia_ts @ R_gz_ts.T
    base_I = total_I - sum(I + parallel_axis(m, r) for m, r, I in children)
    assign_inertial(body, base_mass, base_cg, base_I - parallel_axis(base_mass, base_cg))

    plugin = model.find("plugin[@name='phoenix::TailsitterAlphaAero']")
    for key, val in {
        'c_T': cfg.motor_thrust_coefficient, 'c_mu': cfg.alpha_motor_torque_coefficient,
        'c_mu_T': cfg.alpha_c_mu_t, 'alpha_0': cfg.alpha_zero_lift_rad,
        'alpha_T': cfg.alpha_thrust_installation_rad, 'c_LV': cfg.alpha_c_lv,
        'c_DV': cfg.alpha_c_dv, 'c_LT': cfg.alpha_c_lt, 'c_DT': cfg.alpha_c_dt,
        'c_LV_delta': cfg.alpha_c_lv_delta, 'c_LT_delta': cfg.alpha_c_lt_delta,
        'l_Ty': cfg.alpha_motor_arm_y, 'l_dy': cfg.alpha_flap_arm_y,
        'l_dx': cfg.alpha_flap_arm_x, 'max_motor_speed': cfg.motor_speed_max,
        'motor_time_constant': cfg.motor_time_constant_up,
        'servo_time_constant': cfg.servo_time_constant,
        'servo_rate_limit': cfg.servo_rate_limit_rad_s,
        'left_flap_limit': cfg.left_flap_limit, 'right_flap_limit': cfg.right_flap_limit,
        'rotor_velocity_slowdown': cfg.rotor_velocity_slowdown,
    }.items():
        plugin.find(key).text = str(val)
    ET.SubElement(plugin, 'aero_reference').text = '0 0 0'
    ET.SubElement(plugin, 'exact_actuator_response').text = 'true'
    for motor in model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']"):
        motor.find('maxRotVelocity').text = str(cfg.motor_speed_max)
        motor.find('timeConstantUp').text = str(cfg.motor_time_constant_up)
        motor.find('timeConstantDown').text = str(cfg.motor_time_constant_down)
        motor.find('rotorVelocitySlowdownSim').text = str(cfg.rotor_velocity_slowdown)
        motor.find('turningDirection').text = 'cw' if motor.findtext('motorNumber') == '0' else 'ccw'
    ET.indent(tree, space='  ')
    (dest / 'model.tailsitter.sdf').write_text(ET.tostring(root, encoding='unicode')+'\n')
    (dest / 'worlds').mkdir(exist_ok=True)
    world = ET.parse(GZ / 'worlds/stars_ts.sdf')
    world.find('world/gravity').text = f'0 0 {-cfg.gravity}'
    world.write(dest / 'worlds/stars_ts.sdf', encoding='utf-8', xml_declaration=True)
    print(f"CG height {cg[2]:.7f} m, carrier-adjusted base {base_mass:.6f} kg, "
          f"{len(model.findall('link/collision'))} collision shapes")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', default=SOURCE, type=Path)
    generate(parser.parse_args().out)
