"""
Grows the shape of a tree in Blender and writes it as JSON for build-trees.

  blender -b -P scripts/blender/trees.py -- <outdir> <species> <seed> [<seed> ...]

Blender makes the SHAPE: a trunk, boughs, roots and lumpy crowns, with ambient
occlusion baked per point (rays against the whole tree, so hollows under boughs
and between clumps go dark for real). It writes real-size meshes (Y up, height
in levels, width in squares) in two parts, wood and leaves. Colours are
multipliers on the material's own colour; the node side applies the colour,
centres the trunk, squashes to what the board stretches back, and measures.
"""
import sys
import json
import math
import os
import random

import bmesh
from mathutils import Vector, noise
from mathutils.bvhtree import BVHTree

def aim(yaw, pitch):
    return Vector((math.cos(yaw) * math.cos(pitch), math.sin(pitch), math.sin(yaw) * math.cos(pitch)))


class Mesh:
    def __init__(self):
        self.v, self.f, self.tint = [], [], []

    def add_v(self, p, tint=(1, 1, 1)):
        self.v.append(Vector(p))
        self.tint.append(tint)
        return len(self.v) - 1


def resample(pts, radii, k):
    """Catmull-Rom through the points with k steps per span, so a limb is a curve and not a polyline."""
    if k <= 1 or len(pts) < 3:
        return pts, radii
    out, rr = [], []
    n = len(pts)
    for i in range(n - 1):
        p0, p1, p2, p3 = pts[max(i - 1, 0)], pts[i], pts[i + 1], pts[min(i + 2, n - 1)]
        for j in range(k):
            t = j / k
            t2, t3 = t * t, t * t * t
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3))
            rr.append(radii[i] + (radii[i + 1] - radii[i]) * t)
    out.append(pts[-1])
    rr.append(radii[-1])
    return out, rr


def tube(mesh, pts, radii, sides, salt, ridge=0.1, rings_per_seg=1, lobes=None, hflare=1.0, amt=0.0, flare=None):
    """A limb along points, tapering, closed at its far end. Frames are carried so it does not twist."""
    pts, radii = resample(pts, radii, rings_per_seg)
    rings, prev = [], None
    for i, p in enumerate(pts):
        t = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).normalized()
        if prev is None:
            a = Vector((0, 1, 0)) if abs(t.y) < 0.9 else Vector((1, 0, 0))
            n = t.cross(a).normalized()
        else:
            n = (prev - t * prev.dot(t)).normalized()
        prev = n
        b = t.cross(n)
        ring = []
        for s in range(sides):
            ang = s / sides * math.tau
            bump = 1 + ridge * noise.noise(Vector((math.cos(ang) * 2.0 + salt, math.sin(ang) * 2.0, i * 0.8)))
            off = n * math.cos(ang) + b * math.sin(ang)
            r = radii[i] * bump
            if flare:
                r *= flare(ang, i / max(1, len(pts) - 1))
            if lobes and p.y < hflare:
                # Buttress: the trunk swells toward each root and the swell dies out up the bole.
                w = max(0.0, 1 - max(0.0, p.y + 0.05) / hflare) ** 1.5
                wa = math.atan2(off.z, off.x)
                lob = sum(math.exp(-(math.remainder(wa - y, math.tau) / 0.5) ** 2) for y in lobes)
                r *= 1 + amt * w * lob
            ring.append(mesh.add_v(p + off * r))
        rings.append(ring)
    for i in range(len(rings) - 1):
        for s in range(sides):
            a, b2 = rings[i][s], rings[i][(s + 1) % sides]
            c, d = rings[i + 1][(s + 1) % sides], rings[i + 1][s]
            mesh.f += [(a, b2, c), (a, c, d)]
    tip = mesh.add_v(pts[-1] + (pts[-1] - pts[-2]).normalized() * radii[-1] * 0.6)
    for s in range(sides):
        mesh.f.append((rings[-1][s], rings[-1][(s + 1) % sides], tip))


def blob(mesh, c, rx, ry, rz, salt, tint, rough, sub=2):
    """A lumpy crown mass: a small icosphere pushed about by noise, flatter underneath."""
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=sub, radius=1.0)
    first = len(mesh.v)
    for v in bm.verts:
        d = v.co.normalized()
        k = 1 + rough * noise.noise(d * 1.9 + Vector((salt, salt * 0.7, salt * 1.3)))
        low = 0.62 if d.y < 0 else 1.0
        mesh.add_v(c + Vector((d.x * rx, d.y * ry * low, d.z * rz)) * k, tint)
    bm.verts.ensure_lookup_table()
    for f in bm.faces:
        mesh.f.append(tuple(first + v.index for v in f.verts))
    bm.free()


def ao(parts, rand, rays=14, dist=0.9):
    """Occlusion per point, from rays against every part together. Returns one list per part."""
    verts, polys, owner = [], [], []
    for pi, m in enumerate(parts):
        base = len(verts)
        verts += [tuple(v) for v in m.v]
        polys += [tuple(base + i for i in f) for f in m.f]
    tree = BVHTree.FromPolygons(verts, polys)
    out = []
    for m in parts:
        normals = [Vector((0, 0, 0)) for _ in m.v]
        for f in m.f:
            a, b, c = (m.v[i] for i in f)
            n = (b - a).cross(c - a)
            for i in f:
                normals[i] += n
        res = []
        for i, p in enumerate(m.v):
            n = normals[i].normalized() if normals[i].length else Vector((0, 1, 0))
            hits = 0
            for _ in range(rays):
                d = Vector((rand.gauss(0, 1), rand.gauss(0, 1), rand.gauss(0, 1))).normalized()
                if d.dot(n) < 0:
                    d = -d
                if tree.ray_cast(p + n * 0.02, d, dist)[0] is not None:
                    hits += 1
            res.append(1 - hits / rays)
        out.append(res)
    return out


def lerp(a, b, t):
    return a + (b - a) * t


def along(line, t):
    x = max(0.0, min(0.9999, t)) * (len(line) - 1)
    i = int(x)
    f = x - i
    return line[i][0].lerp(line[i + 1][0], f), lerp(line[i][1], line[i + 1][1], f)


def grow(o, seed):
    """One tree's wood, from the same options the JS recipe reads (height, bole, girth, boughs...)."""
    rand = random.Random(seed * 7919)
    H, W = o["height"], o["width"]
    trunk_h = H * o["bole"]
    girth = o["girth"]
    lean, tilt = o.get("lean", 0.07), o.get("tilt", 0)
    n_roots, spread = o.get("roots", 5), o.get("spread", 1.8)
    bare = bool(o.get("bare"))
    salt = seed * 0.37
    wood, stand = Mesh(), Mesh()

    # Trunk: the recipe's own line (bowed by `lean`, set over by `tilt`), thick at the foot.
    sway = rand.uniform(0, math.tau)
    steps = 4
    line = []
    for i in range(steps + 1):
        t = i / steps
        off = math.sin(t * math.pi) * lean * trunk_h + t * t * tilt * trunk_h
        line.append([Vector((math.cos(sway) * off + math.sin(t * 5 + sway) * lean * 0.3, t * trunk_h, math.sin(sway) * off)), girth * lerp(1.0, 0.45, t ** 0.8)])
    line[0][0].y = -0.05
    r0 = rand.uniform(0, math.tau)
    root_yaws = [r0 + k / n_roots * math.tau + rand.uniform(-0.3, 0.3) for k in range(n_roots)]
    tube(wood, [l[0] for l in line], [l[1] * 1.05 for l in line], 12, salt, ridge=0.18, rings_per_seg=2,
         lobes=root_yaws, hflare=min(1.0, trunk_h * 0.5), amt=max(0.2, (spread - 1.0) * 1.1))

    # Roots: they grow OUT of the trunk, not onto it. Each starts well inside the bole and high up, thickest where it
    # leaves, curves out and down in several steps, and ends blunt at the ground instead of in a thorn.
    base = line[0][0]
    for k in range(n_roots):
        yaw = root_yaws[k]
        reach = girth * 1.6 * rand.uniform(0.8, 1.2)
        d = Vector((math.cos(yaw), 0, math.sin(yaw)))
        rp = [base + Vector((0, 0.85, 0)) + d * girth * 0.3,
              base + Vector((0, 0.42, 0)) + d * (girth * 0.75 + reach * 0.3),
              base + Vector((0, 0.1, 0)) + d * (girth * 0.9 + reach * 0.7),
              base + Vector((0, -0.08, 0)) + d * (girth * 0.9 + reach)]
        tube(wood, rp, [girth * 0.85, girth * 0.6, girth * 0.4, girth * 0.2], 5, salt + k, ridge=0.2, rings_per_seg=2)

    crook = o.get("crook", 0.4)
    tips = []

    def branch(start, d, length, r, depth, depth0, forks, crook, lift, shrink=0.62, record=True):
        pts, cur = [start], d
        for i in range(1, 4):
            cur = (cur + Vector(((rand.random() - 0.5) * crook, lift * 0.5 + (rand.random() - 0.5) * crook * 0.5, (rand.random() - 0.5) * crook))).normalized()
            pts.append(pts[-1] + cur * length / 3)
        rr = [r * lerp(1, 0.42, i / 3) for i in range(4)]
        tube(wood, pts, rr, max(3, (5 if bare else 4) - (depth0 - depth)), salt + depth, ridge=0.14, rings_per_seg=1)
        if record:
            tips.append(pts[-1])
        if depth > 0:
            for _ in range(forks):
                t = 0.4 + rand.random() * 0.5
                i = max(1, round(t * 3))
                side = cur.cross(Vector((rand.random() - 0.5, rand.random() - 0.5, rand.random() - 0.5))).normalized()
                out = (cur * 0.55 + side * 0.8 + Vector((0, lift, 0))).normalized()
                branch(pts[i], out, length * shrink * (0.8 + rand.random() * 0.4), rr[i] * 0.7, depth - 1, depth0, forks, crook, lift, shrink, record)

    # Twin pose: a second trunk out of the first, a third of the way up.
    twin = None
    if o.get("twin"):
        fp, fr = along(line, 0.32)
        before = len(tips)
        branch(fp, aim(rand.uniform(0, math.tau), 1.05), trunk_h * 0.85, fr * 0.72, 0, 0, 0, 0.2, 0.4)
        twin = tips.pop()

    # Boughs from different heights up the trunk, like a stair, by the golden angle.
    count, fr_, to_ = o["boughs"], o["firstBough"], 0.97
    pitch = o.get("pitch", [0.3, 0.85])
    yaw = rand.uniform(0, math.tau)
    for i in range(count):
        t = lerp(fr_, to_, 0.5 if count == 1 else i / (count - 1))
        bp, br = along(line, t)
        yaw += 2.4 + (rand.random() - 0.5) * 0.7
        reach = o["reach"] * lerp(1, 0.6, (t - fr_) / max(0.01, to_ - fr_)) * (0.8 + rand.random() * 0.4)
        depth = 2 if bare else 0
        branch(bp, aim(yaw, lerp(pitch[0], pitch[1], rand.random())), reach, br * 0.55, depth, depth, 2, crook, 0.25)

    top = line[-1][0]
    main_tips = list(tips)
    # The leader: straight on up, so the top of the tree is over its foot.
    depth = 2 if bare else 0
    branch(top, Vector((0, 1, 0)), H * (1 - o["bole"]) * (0.95 if bare else 0.6), line[-1][1] * 0.9, depth, depth, 3, 0.25, 0.5, record=False)

    # Leaves are a stand-in here: they only darken the wood under where the crown will be.
    if not bare:
        blob(stand, Vector((top.x * 0.5, H * 0.8, top.z * 0.5)), W * 0.3, H * 0.15, W * 0.3, salt, (1, 1, 1), 0.1, 2)
        for k in range(3):
            a = k / 3 * math.tau
            blob(stand, Vector((math.cos(a) * W * 0.2, H * 0.62, math.sin(a) * W * 0.2)), W * 0.28, H * 0.12, W * 0.28, salt + k, (1, 1, 1), 0.1, 2)
        for k, t in enumerate(main_tips):
            blob(stand, t + Vector((0, 0.15, 0)), W * 0.2, W * 0.15, W * 0.2, salt + 9 + k, (1, 1, 1), 0.1, 2)

    occ = ao([wood, stand], rand)
    col = [[round(0.64 + 0.36 * a, 4)] * 3 for a in occ[0]]
    rnd = lambda v: [round(c, 4) for c in v]
    return {
        "wood": {"pos": [rnd(v) for v in wood.v], "idx": [i for f in wood.f for i in f], "col": col},
        "top": rnd(top),
        "tips": [rnd(t) for t in ([] if bare else main_tips)],
        "twin": rnd(twin) if twin is not None else None,
    }


def smoothstep(t):
    x = max(0.0, min(1.0, t))
    return x * x * (3 - 2 * x)


def remesh(job):
    """Every limb of one tree, rebuilt along the very same path the JS recipe laid down.

    The recipe keeps all the layout (where boughs leave, where the crowns sit). Here each tube just
    becomes a better one: a smooth curve, more sides, bark ridges, the root flare sampled finely,
    root fins running out on the ground, and occlusion baked against the real crowns."""
    seed = job["seed"]
    rand = random.Random(seed * 104729)
    stand = Mesh()
    for k, c in enumerate(job["crowns"]):
        sx, sy, sz = c["size"]
        blob(stand, Vector(c["at"]), max(sx, 0.02), max(sy, 0.02), max(sz, 0.02), k * 0.31, (1, 1, 1), 0.1, 2)
    limbs = []
    for j, L in enumerate(job["limbs"]):
        pts = [Vector(q[:3]) for q in L["pts"]]
        rad = [q[3] for q in L["pts"]]
        spec = L.get("spec")
        big = spec is not None or max(rad) > 0.09
        sides = 12 if spec else (max(L["sides"], 6) if big else L["sides"])
        rps = 2 if (big and len(pts) <= 8) else 1
        flare = None
        if spec:
            roots, spread, root_top, turn = spec["roots"], spec["spread"], spec["rootTop"], spec["turn"]

            def flare(a, t, roots=roots, spread=spread, root_top=root_top, turn=turn):
                low = 1 - smoothstep(t / root_top)
                lobe = (max(0.0, math.cos((a - turn) * roots)) * 0.5 + 0.5) ** 2
                return 1 + low * (0.25 + lobe * (spread - 1))
        m = Mesh()
        tube(m, pts, rad, sides, seed * 0.37 + j, ridge=0.18 if big else 0.1, rings_per_seg=rps, flare=flare)
        if spec and spec["spread"] >= 2.2:
            # Root fins on the ground, one at each lobe, starting high on the trunk and diving at the far end.
            d0 = (pts[1] - pts[0]).normalized()
            a0 = Vector((0, 1, 0)) if abs(d0.y) < 0.9 else Vector((1, 0, 0))
            n0 = d0.cross(a0).normalized()
            b0 = d0.cross(n0)
            r0 = rad[0]
            length = (pts[-1] - pts[0]).length
            up = min(0.55, length * root_top * 0.9)
            for k in range(min(roots, 7)):
                a = turn + k / roots * math.tau
                off = n0 * math.cos(a) + b0 * math.sin(a)
                d = Vector((off.x, 0, off.z))
                if d.length < 1e-6:
                    continue
                d.normalize()
                reach = r0 * (0.5 + 0.35 * spread) * rand.uniform(0.85, 1.15)
                base = pts[0]
                up2 = min(0.85, length * root_top * 1.2)
                rp = [base + Vector((0, up2, 0)) + d * r0 * 0.3,
                      base + Vector((0, up2 * 0.5, 0)) + d * (r0 * 0.75 + reach * 0.3),
                      base + Vector((0, up2 * 0.12, 0)) + d * (r0 * 0.9 + reach * 0.7),
                      base + Vector((0, -0.08, 0)) + d * (r0 * 0.9 + reach)]
                tube(m, rp, [r0 * 0.75, r0 * 0.55, r0 * 0.38, r0 * 0.2], 5, seed * 0.37 + j + k, ridge=0.2, rings_per_seg=2)
        limbs.append(m)
    occ = ao(limbs + [stand], rand)
    out = []
    for m, o in zip(limbs, occ):
        out.append({"pos": [[round(c, 4) for c in v] for v in m.v], "idx": [i for f in m.f for i in f], "col": [[round(0.64 + 0.36 * a, 4)] * 3 for a in o]})
    return out


def polish(job):
    """Occlusion, damp and moss as per-point colour multipliers for finished props (no geometry changes)."""
    kit = job["kit"]
    prims = job["prims"]
    verts, polys, spans = [], [], []
    for pr in prims:
        base = len(verts)
        verts += [tuple(v) for v in pr["pos"]]
        polys += [tuple(base + i for i in pr["idx"][k:k + 3]) for k in range(0, len(pr["idx"]), 3)]
        spans.append((base, len(pr["pos"])))
    tree = BVHTree.FromPolygons(verts, polys)
    ys = [v[1] for v in verts]
    xs = [v[0] for v in verts]
    zs = [v[2] for v in verts]
    height = max(max(ys), 0.01)
    dist = 0.5 * max(max(xs) - min(xs), max(zs) - min(zs), height)
    rand = random.Random(job["seed"])
    normals = [Vector((0, 0, 0)) for _ in verts]
    for p in polys:
        a, b, c = (Vector(verts[i]) for i in p)
        n = (b - a).cross(c - a)
        for i in p:
            normals[i] += n
    mossy = kit in ("logs", "ruins") and not any(w in job["id"] for w in ("ice", "lava", "crystal", "frost"))
    out = []
    for base, count in spans:
        res = []
        for i in range(base, base + count):
            p = Vector(verts[i])
            n = normals[i].normalized() if normals[i].length else Vector((0, 1, 0))
            hits = 0
            for _ in range(20):
                d = Vector((rand.gauss(0, 1), rand.gauss(0, 1), rand.gauss(0, 1))).normalized()
                if d.dot(n) < 0:
                    d = -d
                if tree.ray_cast(p + n * 0.01, d, dist)[0] is not None:
                    hits += 1
            occ = 1 - hits / 20
            k = 0.48 + 0.52 * occ
            # Patchy, so a surface is never one flat tone; and damper, darker, nearer the ground.
            k *= 0.9 + 0.2 * (noise.noise(p * 2.7 + Vector((job["seed"] * 0.1, 0, 0))) * 0.5 + 0.5)
            k *= 0.82 + 0.18 * smoothstep(p.y / (0.18 * height + 1e-6))
            rgb = [k, k, k]
            if mossy:
                m = max(0.0, n.y - 0.5) * occ * max(0.0, noise.noise(p * 3.3) * 0.5 + 0.5 - 0.42) * 2.4
                m = min(0.5, m + max(0.0, 0.18 - p.y) * 1.2 * occ * 0.6)
                rgb = [k * (1 - 0.18 * m), k * (1 + 0.1 * m), k * (1 - 0.3 * m)]
            res.append([round(c, 4) for c in rgb])
        out.append(res)
    return out


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:]
    jobs_file, outdir = argv[0], argv[1]
    os.makedirs(outdir, exist_ok=True)
    with open(jobs_file) as fh:
        jobs = json.load(fh)
    for job in jobs:
        if "prims" in job:
            res = polish(job)
            with open(os.path.join(outdir, job["id"] + ".polish.json"), "w") as fh:
                json.dump(res, fh)
            print(f"{job['id']}: polished")
            continue
        if "limbs" in job:
            meshes = remesh(job)
            with open(os.path.join(outdir, job["id"] + ".limbs.json"), "w") as fh:
                json.dump(meshes, fh)
            print(f"{job['id']}: {len(meshes)} limbs, {sum(len(m['idx']) for m in meshes) // 3} tris")
            continue
        d = grow(job["o"], job["seed"])
        with open(os.path.join(outdir, job["id"] + ".json"), "w") as fh:
            json.dump(d, fh)
        print(f"{job['id']}: wood {len(d['wood']['idx']) // 3} tris")

