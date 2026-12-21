#!/usr/bin/env python3
"""
Tessellate a STEP model into a textured OBJ visual mesh for the URDF (RViz, Gazebo).

Adapted from amphix_sim/amphix_scenarios/tools/step2obj.py, which writes the same
mesh for AmphiX; this one adds the .mtl file RViz and Gazebo need to find the texture.

The colours the CAD tool stored in the STEP file (per face, else per part) are baked
into a small palette texture: every face gets the UV of its colour's cell, so a single
mesh with a single material shows all the part colours. The URDF <visual> must not set
a <material>, or Gazebo paints over the texture.

Writes, for <stem> = the STEP file name without its extension:
  <out_dir>/<stem>.obj   v/vt/vn, metres; per-face normals smoothed within each CAD face
  <out_dir>/<stem>.mtl   one material whose diffuse map is <stem>.png
  <out_dir>/<stem>.png   the palette texture

The mesh is written in the link frame of the URDF. With --frames FILE, a line
"<stem> x y z roll pitch yaw" there gives the pose of the STEP frame in the link frame,
as a URDF <origin> does (metres; radians, fixed axes X, Y, Z); a model not listed there
is taken to be in the link frame already (only millimetres -> metres).

With --hidden FILE, lines "<stem> <pattern>" there name parts to leave out of the mesh,
because they are hidden inside the model: an fnmatch pattern on the part path gmsh reads
from the STEP file (e.g. Shapes/head_unit/cabin_inside:1/cabin_inside/imu_supporter:1/...),
or <unnamed> for solids the STEP file gives no name.

gmsh 4.12 (Ubuntu 24.04) reads part colours but not colours set on single faces; those
faces then take their part's colour. gmsh 5.0 reads both.

usage:
  python3 tools/step2obj.py cad/joint_unit_a.stp <out_dir> \
      --frames cad/frames.txt --hidden cad/hidden_parts.txt
Needs the gmsh Python module (Ubuntu: python3-gmsh) and numpy.
"""
import argparse
import fnmatch
import math
import os
import struct
import sys
import zlib

import numpy as np

try:
    import gmsh
except ImportError:
    sys.exit('step2obj.py: the gmsh Python module is missing '
             '(Ubuntu: sudo apt install python3-gmsh)')

# Tessellation defaults, in millimetres (the STEP model is read in mm, then scaled to m).
# Curves are split by point count, not by gmsh's curvature sizing (Mesh.MeshSizeFromCurvature),
# which took ~3 min on screwdrive_segment_0 for the same mean accuracy (~0.2 mm); this
# takes seconds, at the cost of up to ~2 mm chord error on large B-spline faces.
# Circles and arcs are split by chord error instead (see circle_segments): small holes and
# bolts, which hold most of the triangles, get few segments, larger circles as many as
# the old fixed 12 points per circle gave them or more. Against a 0.02 mm reference, 0.15 mm
# keeps about the accuracy of the old 12 points per circle (p95 0.12-0.18 mm) with ~30%
# fewer triangles; 0.1 mm is at least as accurate everywhere.
CHORD_TOL = 0.15        # largest chord error (sagitta) on circles and arcs, mm
CIRCLE_POINTS = 6       # minimum points per full circle (arcs pro rata): 60 deg per segment
CURVE_POINTS = 6        # minimum points on any other curve
SIZE_MAX = 8.0          # largest element, mm
SIZE_MIN = 0.5          # smallest element, mm
MM_TO_M = 0.001

DEFAULT_RGB = (173, 181, 189)  # asr_sdm_gray, for faces the STEP file gives no colour
CELL_PX = 16                   # palette cell size, px


def write_png(path, rgb):
    """Write an 8-bit RGB image (H x W x 3 uint8) as PNG, without PIL."""
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        return (struct.pack('>I', len(data)) + tag + data
                + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff))
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n'
                + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 9))
                + chunk(b'IEND', b''))


def rpy_to_R(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def read_frame(path, stem):
    """Pose (R, t in m) of the STEP frame in the link frame, from a --frames file."""
    if path:
        for line in open(path):
            f = line.split('#', 1)[0].split()
            if f and f[0] == stem:
                if len(f) != 7:
                    sys.exit(f'{path}: "{stem}" needs x y z roll pitch yaw')
                v = [float(x) for x in f[1:]]
                return rpy_to_R(*v[3:]), np.array(v[:3])
    return np.eye(3), np.zeros(3)


def read_hidden(path, stem):
    """Part-path patterns of the parts to leave out of <stem>, from a --hidden file."""
    out = []
    if path:
        for line in open(path):
            f = line.split('#', 1)[0].split()
            if len(f) == 2 and f[0] == stem:
                out.append(f[1])
    return out


def part_matches(name, pattern):
    """name: the part path gmsh reads from the STEP file (Shapes/<model>/<part>:1/...)."""
    return name == '' if pattern == '<unnamed>' else fnmatch.fnmatchcase(name, pattern)


def circle_segments(radius, angle, tol, min_points, size_max):
    """
    Count the segments of a circular arc.

    Chord error <= tol, at least min_points per full circle (pro rata), and no segment
    longer than size_max (all in mm).
    """
    n = math.ceil(min_points * angle / (2 * math.pi) - 1e-9)
    n = max(n, math.ceil(radius * angle / size_max - 1e-9))
    if tol < radius:
        n = max(n, math.ceil(angle / (2 * math.acos(1 - tol / radius)) - 1e-9))
    return max(n, 1)


def face_colour(surf, vol_colours):
    r, g, b, a = gmsh.model.getColor(2, surf)
    if a > 0:
        return (r, g, b)
    for v in gmsh.model.getAdjacencies(2, surf)[0]:
        if int(v) in vol_colours:
            return vol_colours[int(v)]
    return DEFAULT_RGB


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('step')
    ap.add_argument('out_dir')
    ap.add_argument('--chord-tol', type=float, default=CHORD_TOL,
                    help='largest chord error on circles and arcs, mm (default %(default)s)')
    ap.add_argument('--circle-points', type=int, default=CIRCLE_POINTS,
                    help='minimum points per full circle (default %(default)s)')
    ap.add_argument('--curve-points', type=int, default=CURVE_POINTS,
                    help='minimum points on other curves (default %(default)s)')
    ap.add_argument('--size-max', type=float, default=SIZE_MAX,
                    help='largest element, mm (default %(default)s)')
    ap.add_argument('--size-min', type=float, default=SIZE_MIN,
                    help='smallest element, mm (default %(default)s)')
    ap.add_argument('--frames', help='file of STEP frame poses in the link frames (see above)')
    ap.add_argument('--hidden', help='file of parts to leave out (see above)')
    args = ap.parse_args()
    stem = os.path.splitext(os.path.basename(args.step))[0]
    R_link, t_link = read_frame(args.frames, stem)
    os.makedirs(args.out_dir, exist_ok=True)

    gmsh.initialize(['', '-nopopup'])
    gmsh.option.setNumber('General.Terminal', 0)
    gmsh.option.setNumber('Geometry.OCCImportLabels', 1)  # read the STEP colours
    gmsh.option.setString('Geometry.OCCTargetUnit', 'MM')
    gmsh.model.occ.importShapes(args.step)
    gmsh.model.occ.synchronize()

    # Parts listed in --hidden for this model are left out (hidden inside it: they would
    # only add triangles). They are meshed with the rest and skipped below; taking them
    # out of the model first costs minutes on a large model.
    patterns = read_hidden(args.hidden, stem)
    solids = [v for _, v in gmsh.model.getEntities(3)]
    hidden = {v for v in solids
              if any(part_matches(gmsh.model.getEntityName(3, v), p) for p in patterns)}
    skip = {int(s) for v in hidden for s in gmsh.model.getAdjacencies(3, v)[1]}
    if hidden:
        print(f'{stem}: left out {len(hidden)} hidden solids')

    gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', 0)
    gmsh.option.setNumber('Mesh.MinimumCirclePoints', args.circle_points)
    gmsh.option.setNumber('Mesh.MinimumCurvePoints', args.curve_points)
    gmsh.option.setNumber('Mesh.MeshSizeMax', args.size_max)
    gmsh.option.setNumber('Mesh.MeshSizeMin', args.size_min)
    for _, c in gmsh.model.getEntities(1):
        if gmsh.model.getType(1, c) != 'Circle':
            continue
        lo, hi = gmsh.model.getParametrizationBounds(1, c)  # the angle, rad
        angle = abs(hi[0] - lo[0])
        k = gmsh.model.getCurvature(1, c, [(lo[0] + hi[0]) / 2])[0]
        if angle > 0 and k > 0:
            n = circle_segments(1 / k, angle, args.chord_tol, args.circle_points,
                                args.size_max)
            gmsh.model.mesh.setTransfiniteCurve(c, n + 1)
    gmsh.model.mesh.generate(2)

    vol_colours = {}
    for _, v in gmsh.model.getEntities(3):
        r, g, b, a = gmsh.model.getColor(3, v)
        if a > 0:
            vol_colours[v] = (r, g, b)

    # Triangles of every CAD face, as node coordinates (mm).
    faces = {}
    for _, s in gmsh.model.getEntities(2):
        if s in skip:
            continue
        types, _, conn = gmsh.model.mesh.getElements(2, s)
        tri = [c for t, c in zip(types, conn) if t == 2]  # 3-node triangles
        if not tri or len(tri[0]) == 0:
            print(f'{stem}: face {s} has no triangles, skipped', file=sys.stderr)
            continue
        tags, xyz, _ = gmsh.model.mesh.getNodes(2, s, includeBoundary=True)
        idx = {int(t): i for i, t in enumerate(tags)}
        xyz = np.asarray(xyz).reshape(-1, 3)
        conn = np.array([idx[int(t)] for t in tri[0]]).reshape(-1, 3)
        faces[s] = (xyz, conn)
    if not faces:
        sys.exit(f'{stem}: no triangles generated')

    # gmsh winds the triangles of a CAD face by the face's orientation in its solid, so
    # they face outward (checked on all asr_sdm models: no solid has a negative signed
    # volume). As a guard, a solid whose signed volume is negative is turned inside out.
    flipped = 0
    for v in solids:
        if v in hidden:
            continue
        surfs = [int(s) for s in gmsh.model.getAdjacencies(3, v)[1] if int(s) in faces]
        vol = 0.0
        for s in surfs:
            xyz, conn = faces[s]
            vol += np.einsum('ij,ij->', xyz[conn[:, 0]],
                             np.cross(xyz[conn[:, 1]], xyz[conn[:, 2]]))
        vol /= 6.0
        if vol < 0:
            for s in surfs:
                faces[s] = (faces[s][0], faces[s][1][:, ::-1].copy())
            flipped += 1

    # Palette: one cell per colour, cells on a power-of-two grid.
    colours = sorted({face_colour(s, vol_colours) for s in faces})
    grid = 1
    while grid * grid < len(colours):
        grid *= 2
    size = grid * CELL_PX
    img = np.zeros((size, size, 3), np.uint8)
    uv = {}
    for i, c in enumerate(colours):
        row, col = divmod(i, grid)
        img[row * CELL_PX:(row + 1) * CELL_PX, col * CELL_PX:(col + 1) * CELL_PX] = c
        # OBJ v runs bottom-up (row 0 of the image is v = 1).
        uv[c] = ((col + 0.5) / grid, 1.0 - (row + 0.5) / grid)
    write_png(os.path.join(args.out_dir, stem + '.png'), img)

    # Vertices are per face (CAD faces meet at sharp edges and may differ in colour);
    # normals are area-weighted averages of the triangles around a vertex in its face.
    V, N, F, colour_of_face = [], [], [], []
    base = 0
    for s, (xyz, conn) in faces.items():
        tris = xyz[conn]
        fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        keep = np.linalg.norm(fn, axis=1) > 1e-12
        conn, fn = conn[keep], fn[keep]
        vn = np.zeros_like(xyz)
        for k in range(3):
            np.add.at(vn, conn[:, k], fn)
        ln = np.linalg.norm(vn, axis=1, keepdims=True)
        vn = np.divide(vn, ln, out=np.zeros_like(vn), where=ln > 0)
        V.append(xyz * MM_TO_M)
        N.append(vn)
        F.append(conn + base)
        colour_of_face += [colours.index(face_colour(s, vol_colours))] * len(conn)
        base += len(xyz)
    V, N, F = np.concatenate(V), np.concatenate(N), np.concatenate(F)
    colour_of_face = np.array(colour_of_face)

    # Drop vertices no triangle uses (degenerate triangles removed above).
    used = np.unique(F)
    remap = np.full(len(V), -1)
    remap[used] = np.arange(len(used))
    V, N, F = V[used], N[used], remap[F]
    V = V @ R_link.T + t_link  # STEP frame -> link frame
    N = N @ R_link.T

    # The material is named after the mesh: RViz and Gazebo keep materials by name, and
    # each mesh has its own texture.
    with open(os.path.join(args.out_dir, stem + '.mtl'), 'w') as f:
        f.write(f'# generated by step2obj.py from {os.path.basename(args.step)}\n'
                f'newmtl {stem}\n'
                'Ka 0.2 0.2 0.2\n'
                'Kd 1.0 1.0 1.0\n'
                'Ks 0.1 0.1 0.1\n'
                'Ns 20\n'
                'd 1.0\n'
                'illum 2\n'
                f'map_Kd {stem}.png\n')

    obj = os.path.join(args.out_dir, stem + '.obj')
    with open(obj, 'w') as f:
        f.write(f'# generated by step2obj.py from {os.path.basename(args.step)}\n')
        f.write(f'mtllib {stem}.mtl\n')
        f.write(''.join('v %.7f %.7f %.7f\n' % tuple(p) for p in V))
        f.write(''.join('vt %.6f %.6f\n' % uv[c] for c in colours))
        f.write(''.join('vn %.6f %.6f %.6f\n' % tuple(n) for n in N))
        f.write(f'usemtl {stem}\n')
        f.write(''.join(f'f {a}/{t}/{a} {b}/{t}/{b} {c}/{t}/{c}\n'
                        for (a, b, c), t in zip(F + 1, colour_of_face + 1)))

    gmsh.finalize()
    ext = (V.max(0) - V.min(0)).round(4)
    print(f'{os.path.basename(args.step)}: {len(F)} triangles, {len(colours)} colours, '
          f'{flipped} solids turned outward, extent {ext} m -> {obj}')


if __name__ == '__main__':
    main()
