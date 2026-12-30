#!/usr/bin/env python3
"""Rebuild the five visual meshes from the FIN_SUPPORT_SHORT CAD export.

Run offline with numpy, scipy, vtk, gmsh, fast-simplification and pycollada.
The assembled NPZ files already include the transforms in live_assembly.json.
"""
import argparse
from datetime import datetime
import json
from pathlib import Path

import collada as dae
import fast_simplification
import gmsh
import numpy as np
from scipy.spatial.transform import Rotation
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

# Original component numbers, in order. Retain more detail around the nose,
# hatch and tail. Component 10 alone has over 340,000 input triangles.
BUDGETS = [12000, 6500, 9500, 5500, 3500, 7200, 7200, 3500, 4500, 13500,
           4500, 4200, 4200, 2600, 2600]
SHELL = (0.76, 0.79, 0.89)
COLORS = {3: (0.68, 0.72, 0.81), 4: (0.62, 0.67, 0.77),
          5: (0.69, 0.73, 0.83), 8: (0.69, 0.73, 0.83),
          6: (0.71, 0.75, 0.85), 7: (0.71, 0.75, 0.85),
          14: (0.48, 0.53, 0.66), 15: (0.48, 0.53, 0.66)}
MOTOR = (0.31, 0.36, 0.42)
PROP = (0.034, 0.048, 0.068)
MOTOR_Y = 26.691395510309
HUB_Z = -72.91321245767
# CAD +X is starboard, +Y dorsal, -Z nose. Gazebo +Y is port, +Z nose.
CAD_TO_GZ = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], dtype=float)


def read_step(path):
    gmsh.clear()
    gmsh.model.occ.importShapes(str(path))
    gmsh.model.occ.synchronize()
    gmsh.model.mesh.importStl()
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    order = np.argsort(tags)
    _, indices = gmsh.model.mesh.getElementsByType(2)
    return xyz.reshape(-1, 3), order[np.searchsorted(tags[order], indices)].reshape(-1, 3)


def reduce_mesh(v, f, budget):
    # Weld CAD face seams before simplification, then re-split sharp edges for
    # shading. Work in millimetres until after quadric decimation.
    v, inverse = np.unique(v.round(5), axis=0, return_inverse=True)
    f = inverse.reshape(-1)[f]
    a, b, c = v[f].transpose(1, 0, 2)
    f = f[np.linalg.norm(np.cross(b-a, c-a), axis=1) > 1e-8]
    if len(f) > budget:
        v, f = fast_simplification.simplify(v, f.astype(np.int32), target_count=budget)
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(v, deep=True))
    cells = vtk.vtkCellArray()
    cells.SetData(3, numpy_to_vtkIdTypeArray(f.astype(np.int64).ravel(), deep=True))
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.SetFeatureAngle(40)
    normals.ConsistencyOff()  # Winding comes from the oriented CAD faces.
    normals.SplittingOn()
    normals.Update()
    out = normals.GetOutput()
    xyz = vtk_to_numpy(out.GetPoints().GetData())
    faces = vtk_to_numpy(out.GetPolys().GetConnectivityArray()).reshape(-1, 3)
    # Weight by corner angle, so a fan of narrow CAD triangles does not
    # produce false ridges on the large smooth panels.
    n = np.zeros_like(xyz)
    for i in range(3):
        indices = faces[:, i]
        a = xyz[faces[:, (i+1) % 3]] - xyz[indices]
        b = xyz[faces[:, (i+2) % 3]] - xyz[indices]
        cross = np.cross(a, b)
        area = np.linalg.norm(cross, axis=1)
        angle = np.arctan2(area, (a*b).sum(axis=1))
        np.add.at(n, indices, cross * (angle / np.maximum(area, 1e-15))[:, None])
    lengths = np.linalg.norm(n, axis=1)
    n /= np.maximum(lengths, 1e-12)[:, None]
    n[lengths < 1e-12] = vtk_to_numpy(out.GetPointData().GetNormals())[lengths < 1e-12]
    assert np.isfinite(xyz).all() and np.isfinite(n).all() and faces.max() < len(xyz)
    return xyz, n, faces


def write_dae(path, parts, pivot, angles=(0, 0, 0)):
    doc = dae.Collada()
    stamp = datetime(2026, 12, 1)
    doc.assetInfo = dae.asset.Asset(created=stamp, modified=stamp, unitname='meter',
                                    unitmeter=1.0, upaxis=dae.asset.UP_AXIS.Z_UP)
    nodes = []
    basis = Rotation.from_euler('xyz', angles).as_matrix()
    count = 0
    for name, (vertices, normals, faces), color in parts:
        count += len(faces)
        xyz = (vertices - pivot) @ CAD_TO_GZ.T @ basis / 1000
        n = normals @ CAD_TO_GZ.T @ basis
        # The default sun is almost parallel to a standing wing. Retain
        # the light CAD finish on the shaded side without changing the world.
        fill = tuple(0.095 * c**2 for c in color)
        effect = dae.material.Effect(name+'-fx', [], 'phong', ambient=(*color, 1.0),
                                     emission=(*fill, 1.0),
                                     diffuse=(*color, 1.0), specular=(0.19, 0.19, 0.22, 1),
                                     shininess=32.0)
        mat = dae.material.Material(name+'-mat', name, effect)
        doc.effects.append(effect)
        doc.materials.append(mat)
        pos = dae.source.FloatSource(name+'-pos', xyz.round(8).astype('f'), ('X','Y','Z'))
        norm = dae.source.FloatSource(name+'-n', n.round(6).astype('f'), ('X','Y','Z'))
        geometry = dae.geometry.Geometry(doc, name+'-geo', name, [pos, norm])
        inputs = dae.source.InputList()
        inputs.addInput(0, 'VERTEX', '#'+pos.id)
        inputs.addInput(1, 'NORMAL', '#'+norm.id)
        tris = geometry.createTriangleSet(np.repeat(faces.ravel(), 2), inputs, name+'-sym')
        geometry.primitives.append(tris)
        doc.geometries.append(geometry)
        material = dae.scene.MaterialNode(name+'-sym', mat, inputs=[])
        nodes.append(dae.scene.Node(name, children=[dae.scene.GeometryNode(geometry, [material])]))
    scene = dae.scene.Scene('aircraft', nodes)
    doc.scenes.append(scene)
    doc.scene = scene
    doc.write(str(path))
    print(path.name, count, 'triangles')


def export(root, out):
    out.mkdir(parents=True, exist_ok=True)
    src = root/'stability_check'
    views = root/'CATIA_7x5_VIEWS'
    report = json.loads((src/'geometry_report.json').read_text())
    # Put the two tail feet on the bottom face of the original 60 mm collision box.
    origin = np.array([0, MOTOR_Y, report['ground_z_mm'] - 30])
    fixed = []
    for index, budget in enumerate(BUDGETS, 1):
        with np.load(src/f'mesh_{index:02d}.npz', allow_pickle=False) as mesh:
            part = (f'cad_{index:02d}', reduce_mesh(mesh['vertices'], mesh['triangles'], budget),
                    COLORS.get(index, SHELL))
        if index not in (5, 8):
            fixed.append(part)
            continue
        # Pin centres on the inner and outer wing (STEP 06/09 and 07/11).
        sign, side = (-1, 'left') if index == 5 else (1, 'right')
        inner = np.array([sign*120.7769, 24.4869, 97.5739])
        outer = np.array([sign*340.6104, 27.4393, 95.4134])
        hinge = (inner + outer)/2
        axis = CAD_TO_GZ @ ((inner - outer)*sign)
        roll = np.arctan2(axis[2], np.linalg.norm(axis[:2]))
        yaw = np.arctan2(-axis[0], axis[1])
        angles = [roll, 0, yaw]
        print(side, 'elevon pose', np.r_[CAD_TO_GZ @ (hinge-origin)/1000, angles].round(10))
        write_dae(out/f'elevon_{side}.dae', [part], hinge, angles)
    gmsh.initialize()
    try:
        gmsh.option.setNumber('General.Terminal', 0)
        gmsh.option.setNumber('Mesh.StlLinearDeflection', 0.025)
        gmsh.option.setNumber('Mesh.StlLinearDeflectionRelative', 0)
        gmsh.option.setNumber('Mesh.StlAngularDeflection', 0.145)
        for sign, side in ((-1, 'L'), (1, 'R')):
            hub = np.array([sign*173, MOTOR_Y, HUB_Z])
            motor = reduce_mesh(*read_step(views/f'MOTOR_LOW_{side}.step'), 1600)
            prop = reduce_mesh(*read_step(views/f'PROP_7x5_{side}.step'), 4800)
            fixed.append(('motor_'+side, motor, MOTOR))
            print(side, 'prop pose', (CAD_TO_GZ @ (hub-origin)/1000).round(10))
            write_dae(out/f'prop_{side}.dae', [('prop_'+side, prop, PROP)], hub)
    finally:
        gmsh.finalize()
    write_dae(out/'airframe.dae', fixed, origin)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fin_support_short', type=Path)
    parser.add_argument('--out', type=Path, default=Path(__file__).resolve().parent/'meshes')
    args = parser.parse_args()
    export(args.fin_support_short, args.out)
