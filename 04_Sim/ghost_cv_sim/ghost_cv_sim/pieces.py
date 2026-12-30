"""Splits the pins and cups out of the Override field CAD and gives everything collision shapes.

The upstream field is one static visual. Here each pin and cup becomes its own dynamic model,
goals and loaders get static collision, and the leftover meshes stay as the scenery.
No ROS imports. Output is cached; it is rebuilt when a source mesh or this file changes.
"""
import json
import math
import os

import numpy as np
import yaml

GREY_CUP, CLEAR_CUP, BLUE, YELLOW, RED = 6, 9, 2, 12, 14    # material_<n>.stl
GOAL_BODY = (2, 6, 14)
FLOOR = 7
SPLIT_MATERIALS = (BLUE, GREY_CUP, CLEAR_CUP, YELLOW, RED)
CELL, TAG_CELL, TAG_MATERIALS = 0.004, 0.0015, (1, 3, 15)    # mesh detail kept, metres
PIN_COLOURS = {                                             # (head, tail), head is local +z
    "RedBluePin": (RED, BLUE), "BlueYellowPin": (BLUE, YELLOW),
    "RedYellowPin": (RED, YELLOW), "YellowPin": (YELLOW, YELLOW)}

# Collision dimensions measured from the CAD, metres.
PIN_HALF, FLANGE_R, FLANGE_H, SHAFT_R = 0.0825, 0.0372, 0.016, 0.020
CUP_HALF, CUP_R, CUP_BASE_H, CUP_BODY_R = 0.0825, 0.0400, 0.007, 0.032
SOCKET_R, CUP_FLOOR, CUP_RIM = 0.029, 0.082, 0.158
TAG = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])


# ------------------------------------------------------------------------------- meshes
def read_stl(path):
    return np.frombuffer(open(path, "rb").read()[84:], dtype=TAG)["v"].astype(float)


def write_stl(path, tris):
    rec = np.zeros(len(tris), dtype=TAG)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    rec["n"] = normal / np.maximum(np.linalg.norm(normal, axis=1), 1e-12)[:, None]
    rec["v"] = tris
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + np.uint32(len(tris)).tobytes())
        f.write(rec.tobytes())


def simplify(tris, cell):
    """Vertex clustering: merge vertices within a grid cell and drop collapsed triangles."""
    verts = tris.reshape(-1, 3)
    _, inverse = np.unique(np.floor(verts / cell).astype(np.int64), axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    count = np.bincount(inverse)
    centres = np.stack([np.bincount(inverse, verts[:, k]) / count for k in range(3)], axis=1)
    faces = inverse.reshape(-1, 3)
    good = ((faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2]))
    faces = faces[good]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return centres[faces[np.sort(first)]]


def components(tris):
    """Triangle-index arrays of the connected pieces of a mesh."""
    verts = np.round(tris.reshape(-1, 3) * 20000).astype(np.int64)
    unique, inverse = np.unique(verts, axis=0, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    label = np.arange(len(unique))
    while True:
        new = label.copy()
        low = label[faces].min(axis=1)
        for k in range(3):
            np.minimum.at(new, faces[:, k], low)
        new = new[new]
        if np.array_equal(new, label):
            break
        label = new
    of_face = label[faces[:, 0]]
    order = np.argsort(of_face, kind="stable")
    return np.split(order, np.flatnonzero(np.diff(of_face[order])) + 1)


def hull_points(pts):
    """Extreme vertices in many directions: enough for a tight projected bounding box."""
    dirs = np.array([(x, y, z) for x in (-2, -1, 0, 1, 2) for y in (-2, -1, 0, 1, 2)
                     for z in (-2, -1, 0, 1, 2) if (x, y, z) != (0, 0, 0)], float)
    return pts[np.unique(np.argmax(pts @ dirs.T, axis=0))]


def rotation_to(axis):
    """Quaternion (x, y, z, w) taking local +z onto `axis`, and its matrix."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    if a[2] < -0.999:
        q = np.array([1.0, 0.0, 0.0, 0.0])
    else:
        q = np.array([-a[1], a[0], 0.0, 1.0 + a[2]])
        q /= np.linalg.norm(q)
    x, y, z, w = q
    matrix = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return q, matrix


# ----------------------------------------------------------------------- classification
def _part(mat, tris):
    pts = tris.reshape(-1, 3)
    return {"mat": mat, "tris": tris, "lo": pts.min(0), "hi": pts.max(0),
            "mid": (pts.min(0) + pts.max(0)) / 2}


def _piece(kind, parts, axis=(0, 0, 1)):
    pts = np.vstack([p["tris"].reshape(-1, 3) for p in parts])
    return {"type": kind, "parts": parts, "pos": (pts.min(0) + pts.max(0)) / 2,
            "axis": np.asarray(axis, float), "points": pts}


def classify(meshes):
    """meshes: {material: triangles}. Returns (pieces, goals, {material: leftover triangles})."""
    pin_parts, cup_parts, goals, keep = [], {}, [], {}
    for mat, tris in meshes.items():
        static = np.ones(len(tris), bool)
        if mat in SPLIT_MATERIALS:
            for ids in components(tris):
                part = _part(mat, tris[ids])
                size, mid = part["hi"] - part["lo"], part["mid"]
                if part["hi"][2] < 0.01 or np.abs(mid[:2]).max() > 1.75:
                    continue                              # floor tape, walls, loaders
                footprint = size[:2].max()
                if mat in GOAL_BODY and 0.13 < footprint < 0.16:
                    goals.append(part)
                elif mat in (GREY_CUP, CLEAR_CUP) and 0.075 < footprint < 0.085 and size[2] > 0.07:
                    cup_parts.setdefault(tuple(np.round(mid[:2], 2)), []).append(part)
                    static[ids] = False
                elif mat in (BLUE, YELLOW, RED) and 0.07 < footprint < 0.1 and size.max() > 0.07:
                    pin_parts.append(part)
                    static[ids] = False
        keep[mat] = tris[static]

    pieces = [_piece("Cup", parts) for parts in cup_parts.values()]
    halves = []
    for p in pin_parts:                                   # all-yellow pins are one 165 mm part
        if (p["hi"] - p["lo"]).max() > 0.13:
            pieces.append(_piece("YellowPin", [p]))
        else:
            halves.append(p)
    used = set()
    for i, p in enumerate(halves):
        if p["mat"] == YELLOW or i in used:
            continue
        near = [(np.linalg.norm(o["mid"] - p["mid"]), j) for j, o in enumerate(halves)
                if j != i and j not in used and o["mat"] != p["mat"]]
        dist, j = min(near)
        if dist > 0.1:
            raise RuntimeError("unpaired pin half at %s" % np.round(p["mid"], 3))
        used.update((i, j))
        pair = {p["mat"]: p, halves[j]["mat"]: halves[j]}
        kind = next(k for k, c in PIN_COLOURS.items() if set(c) == set(pair))
        head, tail = PIN_COLOURS[kind]
        axis = pair[head]["mid"] - pair[tail]["mid"]
        axis[np.abs(axis) < 0.01] = 0                     # CAD pins are exactly level or upright
        pieces.append(_piece(kind, [pair[head], pair[tail]], axis))
    if len(used) != len(halves):
        raise RuntimeError("%d pin halves did not pair up" % (len(halves) - len(used)))
    pieces.sort(key=lambda o: (o["type"], round(o["pos"][0], 2), round(o["pos"][1], 2)))
    return pieces, goals, keep


# ---------------------------------------------------------------------------------- SDF
def _collision(name, shape, pose=(0, 0, 0, 0, 0, 0), mu=0.8):
    return ('<collision name="%s"><pose>%.5f %.5f %.5f %.5f %.5f %.5f</pose><geometry>%s</geometry>'
            "<surface><friction><ode><mu>%.2f</mu><mu2>%.2f</mu2></ode></friction>"
            "<contact><ode><max_vel>0.8</max_vel><min_depth>0.001</min_depth></ode></contact>"
            "<bounce><restitution_coefficient>0.25</restitution_coefficient><threshold>0.2</threshold></bounce>"
            "</surface></collision>" % ((name,) + tuple(pose) + (shape, mu, mu)))


def _cylinder(radius, length):
    return "<cylinder><radius>%.5f</radius><length>%.5f</length></cylinder>" % (radius, length)


def _box(x, y, z):
    return "<box><size>%.5f %.5f %.5f</size></box>" % (x, y, z)


def _ring(name, cx, cy, z0, z1, inner, outer, mu, sides=8):
    """A hollow socket made of boxes, so a pin can sit inside it."""
    mid, width = (inner + outer) / 2, 2 * outer * math.tan(math.pi / sides)
    out = []
    for i in range(sides):
        a = 2 * math.pi * i / sides
        out.append(_collision("%s%d" % (name, i), _box(outer - inner, width, z1 - z0),
                              (cx + mid * math.cos(a), cy + mid * math.sin(a), (z0 + z1) / 2,
                               0, 0, a), mu))
    return "".join(out)


def piece_collisions(kind, mu):
    """Collision shapes in the piece's own frame (origin at its centre, long axis z)."""
    if kind == "Cup":
        return (_collision("base", _cylinder(CUP_R, CUP_BASE_H), (0, 0, CUP_BASE_H / 2 - CUP_HALF, 0, 0, 0), mu)
                + _collision("body", _cylinder(CUP_BODY_R, CUP_FLOOR - CUP_BASE_H),
                             (0, 0, (CUP_BASE_H + CUP_FLOOR) / 2 - CUP_HALF, 0, 0, 0), mu)
                + _ring("rim", 0, 0, CUP_FLOOR - CUP_HALF, CUP_RIM - CUP_HALF, SOCKET_R, CUP_R, mu))
    return (_collision("flange", _cylinder(FLANGE_R, FLANGE_H), mu=mu)
            + _collision("shaft", _cylinder(SHAFT_R, 2 * PIN_HALF), mu=mu))


def inertia(mass, radius, length):
    """(ixx, iyy, izz) of a solid cylinder along z."""
    side = mass * (3 * radius ** 2 + length ** 2) / 12
    return side, side, mass * radius ** 2 / 2


def goal_collisions(goals, pieces, mu):
    """Static collision for each goal; hollow where a pin sits in its top."""
    out = []
    for i, g in enumerate(goals):
        x, y, top = g["mid"][0], g["mid"][1], g["hi"][2]
        pins = [p for p in pieces if p["type"] != "Cup" and np.hypot(*(p["pos"][:2] - (x, y))) < 0.03]
        if pins:
            z = pins[0]["pos"][2]
            rim, floor = z - FLANGE_H / 2 - 0.0015, max(0.01, z - PIN_HALF - 0.003)
        else:
            rim, floor = top, max(0.01, top - 0.06)
        out.append(_collision("goal%d_body" % i, _cylinder(0.072, floor), (x, y, floor / 2, 0, 0, 0), mu))
        out.append(_ring("goal%d_rim" % i, x, y, floor, rim, SOCKET_R, 0.054, mu))
    return "".join(out)


# --------------------------------------------------------------------------- generation
def _colour_materials(assets):
    """{material number: <visual> extras} copied from the upstream model."""
    import xml.etree.ElementTree as ET
    model = ET.parse(os.path.join(assets, "models", "override_field", "model.sdf")).getroot()
    out = {}
    for visual in model.iter("visual"):
        n = int(visual.get("name").rsplit("_", 1)[1])
        out[n] = "".join(ET.tostring(visual.find(t), encoding="unicode").strip()
                         for t in ("transparency", "material") if visual.find(t) is not None)
    return out


def _visual(name, path, extras):
    return ('<visual name="%s"><cast_shadows>false</cast_shadows><geometry><mesh><uri>file://%s'
            "</uri></mesh></geometry>%s</visual>" % (name, path, extras))


def generate(assets, out_dir, physics):
    """Write meshes + field.json into out_dir and return the loaded result."""
    mesh_dir = os.path.join(assets, "meshes", "colored")
    sources = [os.path.join(mesh_dir, "material_%d.stl" % n) for n in range(1, 16)]
    stamp = [[os.path.getsize(p), os.path.getmtime(p)] for p in sources + [__file__]] + [physics]
    stamp = json.loads(json.dumps(stamp))
    cache = os.path.join(out_dir, "field.json")
    if os.path.isfile(cache):
        with open(cache) as f:
            data = json.load(f)
        if data["stamp"] == stamp:
            return data

    os.makedirs(out_dir, exist_ok=True)
    pieces, goals, keep = classify({n: read_stl(p) for n, p in enumerate(sources, 1)})
    extras = _colour_materials(assets)
    mu = float(physics["friction"])

    scenery = []
    for n, tris in keep.items():
        if len(tris):
            path = os.path.abspath(os.path.join(out_dir, "static_%d.stl" % n))
            # Floor tape and marks: thin shapes that simplify() would erase, and whose triangles
            # face down in the CAD (so they were never drawn). Keep them whole, facing up.
            flat = ((tris[:, :, 2] > 1e-4) & (tris[:, :, 2] < 0.0012)).all(axis=1)
            marks = tris[flat].copy()
            down = np.cross(marks[:, 1] - marks[:, 0], marks[:, 2] - marks[:, 0])[:, 2] < 0
            marks[down] = marks[down][:, ::-1]
            marks[:, :, 2] = 0.0012
            body = simplify(tris[~flat], TAG_CELL if n in TAG_MATERIALS else CELL)
            write_stl(path, np.concatenate([body, marks]))
            scenery.append(_visual("field_material_%d" % n, path, extras[n]))

    # One mesh per piece type, shared by every instance.
    shapes = {}
    for p in pieces:
        if p["type"] in shapes:
            continue
        _, matrix = rotation_to(p["axis"])
        visuals = []
        for part in p["parts"]:
            path = os.path.abspath(os.path.join(out_dir, "%s_%d.stl" % (p["type"], part["mat"])))
            write_stl(path, simplify((part["tris"] - p["pos"]) @ matrix, CELL))
            visuals.append(_visual("m%d" % part["mat"], path, extras[part["mat"]]))
        shapes[p["type"]] = {"visual": "".join(visuals),
                             "points": np.round(hull_points((p["points"] - p["pos"]) @ matrix), 4).tolist()}

    models, rows = [], []
    for i, p in enumerate(pieces):
        kind = p["type"]
        name = "piece_%d_%s" % (i, "cup" if kind == "Cup" else "pin")
        quat, _ = rotation_to(p["axis"])
        mass = float(physics["cup_mass" if kind == "Cup" else "pin_mass"])
        ixx, iyy, izz = inertia(mass, CUP_R if kind == "Cup" else SHAFT_R * 1.25, 2 * PIN_HALF)
        x, y, z = p["pos"]
        sinp = max(-1.0, min(1.0, 2 * (quat[3] * quat[1] - quat[2] * quat[0])))
        rpy = (math.atan2(2 * (quat[3] * quat[0] + quat[1] * quat[2]), 1 - 2 * (quat[0] ** 2 + quat[1] ** 2)),
               math.asin(sinp),
               math.atan2(2 * (quat[3] * quat[2] + quat[0] * quat[1]), 1 - 2 * (quat[1] ** 2 + quat[2] ** 2)))
        models.append(
            '<model name="%s"><pose>%.5f %.5f %.5f %.5f %.5f %.5f</pose>'
            "<allow_auto_disable>true</allow_auto_disable><link name=\"link\">"
            "<velocity_decay><linear>0.01</linear><angular>0.05</angular></velocity_decay>"
            "<inertial><mass>%.4f</mass><inertia><ixx>%.3e</ixx><iyy>%.3e</iyy><izz>%.3e</izz>"
            "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>%s%s</link></model>"
            % ((name, x, y, z) + rpy + (mass, ixx, iyy, izz, piece_collisions(kind, mu), shapes[kind]["visual"])))
        rows.append({"type": kind, "model": name, "pos": [round(float(v), 4) for v in p["pos"]],
                     "quat": [round(float(v), 6) for v in quat], "points": shapes[kind]["points"]})
    for g in goals:
        pts = hull_points(g["tris"].reshape(-1, 3))
        rows.append({"type": "Goal", "occluder": True, "pos": [float(g["mid"][0]), float(g["mid"][1]), 0.0],
                     "quat": [0, 0, 0, 1],
                     "points": np.round(pts - [g["mid"][0], g["mid"][1], 0], 4).tolist()})

    colours = {}
    for n, xml in extras.items():
        rgba = [float(v) for v in xml.split("<diffuse>")[1].split("</diffuse>")[0].split()]
        clear = float(xml.split("<transparency>")[1].split("<")[0]) if "<transparency>" in xml else 0.0
        colours[n] = rgba[:3] + [round(max(0.25, 1 - clear), 2)]
    view = {"static": [{"mesh": "static_%d.stl" % n, "rgba": colours[n]} for n, t in keep.items() if len(t)],
            "types": {p["type"]: [{"mesh": "%s_%d.stl" % (p["type"], part["mat"]), "rgba": colours[part["mat"]]}
                                  for part in p["parts"]] for p in pieces}}
    sockets = []
    for g in goals:
        on_top = [p for p in pieces if p["type"] != "Cup" and np.hypot(*(p["pos"][:2] - g["mid"][:2])) < 0.03]
        z = float(on_top[0]["pos"][2]) if on_top else float(g["hi"][2]) + 0.0095
        sockets.append([float(g["mid"][0]), float(g["mid"][1]), z])
    data = {"stamp": stamp, "view": view, "sockets": sockets, "objects": rows, "scenery": "".join(scenery),
            "collisions": goal_collisions(goals, pieces, mu), "pieces": "".join(models)}
    with open(cache, "w") as f:
        json.dump(data, f)
    return data


def cache_dir(vexu_home):
    return os.path.join(vexu_home, "build", "ghost_cv_sim_field")


def load_physics(path):
    with open(path) as f:
        return yaml.safe_load(f)
