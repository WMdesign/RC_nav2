"""专用 SDF 1.6 采样器。只支持本场地确认的竖直棱柱、圆柱及三角网格。"""

import xml.etree.ElementTree as ET
import numpy as np, yaml, csv, hashlib, sys
from pathlib import Path

C = Path(__file__).resolve().parents[1]
S = C.parent / "robocon_simulation"


def read(f):
    return yaml.safe_load(Path(f).read_text())


def vec(s):
    return np.fromstring(s, sep=" ")


def pose(el):
    x, y, z, a, b, t = vec(el.findtext("pose", "0 0 0 0 0 0"))
    if a or b or (el.find("pose") is not None and el.find("pose").attrib):
        raise ValueError("unsupported SDF frame")
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1]])


def walk(parent, t):
    for m in parent.findall("model"):
        mt = t @ pose(m)
        yield from walk(m, mt)
        for link in m.findall("link"):
            for col in link.findall("collision"):
                vis = link.find(
                    "visual[@name='%s']" % col.get("name").replace("_collision", "_visual")
                )
                assert vis is not None and vis.findtext("pose") == col.findtext("pose")
                assert (
                    ET.tostring(vis.find("geometry")).strip()
                    == ET.tostring(col.find("geometry")).strip()
                )
                yield col.get("name"), mt @ pose(link) @ pose(col), col.find("geometry")[0]


def mesh(g):
    pts, faces = [], []
    for line in (S / "worlds" / g.findtext("uri")).read_text().splitlines():
        if line.startswith("v "):
            pts.append(vec(line[2:]))
        if line.startswith("f "):
            faces.append([int(i) - 1 for i in line.split()[1:]])
    return np.array(pts) * vec(g.findtext("scale")), np.array(faces)


def triangles(pts, faces, X, Y):
    # 将格心垂直射线投影为 XY 点。重心坐标非负才落入三角形，同格取最高交点。
    top = np.full_like(X, -np.inf)
    for a, b, c in pts[faces]:
        u, v = b - a, c - a
        d = u[0] * v[1] - u[1] * v[0]
        if abs(d) < 1e-14:
            continue
        x, y = X - a[0], Y - a[1]
        i, j = (x * v[1] - y * v[0]) / d, (u[0] * y - u[1] * x) / d
        ok = (i >= -1e-10) & (j >= -1e-10) & (i + j <= 1 + 1e-10)
        top[ok] = np.maximum(top[ok], a[2] + u[2] * i[ok] + v[2] * j[ok])
    return top


def generate(out, r=0.05, origin=(-6.75, -2.6), shape=(265, 102), boundary=None):
    out.mkdir(exist_ok=True, parents=True)
    path = S / "worlds/ROBOCON2027.world"
    world = ET.parse(path).find("world")
    plane = ET.parse(S / "models/ground_plane/model.sdf").find(".//collision")
    if (
        world.find("include/uri[.='model://ground_plane']") is None
        or plane.findtext("geometry/plane/normal") != "0 0 1"
    ):
        raise ValueError("no verified ground")
    w, h = shape
    x, y = [o + (np.arange(n) + 0.5) * r for o, n in zip(origin, shape)]
    # 水平无限碰撞平面 z=0 是实际观测。无地面时拒绝生成，不能按空白补零。
    z = np.zeros((h, w))
    ceiling = np.full_like(z, np.nan)
    objects, records = [], []
    for name, t, g in walk(world, np.eye(4)):
        center = t[:3, 3]
        R = t[:3, :3]
        if g.tag == "box":
            a, b, c = vec(g.findtext("size")) / 2
            poly = np.array([[-a, -b], [a, -b], [a, b], [-a, b]]) @ R[:2, :2].T + center[:2]
            half = abs(R) @ [a, b, c]
        elif g.tag == "cylinder":
            a = float(g.findtext("radius"))
            half = np.array([a, a, float(g.findtext("length")) / 2])
        elif g.tag == "mesh":
            pts, faces = mesh(g)
            pts = pts @ R.T + center
        else:
            raise ValueError(g.tag)
        lo, hi = (pts.min(0), pts.max(0)) if g.tag == "mesh" else (center - half, center + half)
        # 只在包围盒附近做精确判定。横梁还需检测与格子的正面积相交。
        u, v = [
            np.flatnonzero((p > l - r / 2 + 1e-11) & (p < hh + r / 2 - 1e-11))
            for p, l, hh in zip((x, y), lo, hi)
        ]
        I = np.ix_(v, u)
        X, Y = np.meshgrid(x[u], y[v])
        if g.tag == "mesh":
            top = triangles(pts, faces, X, Y)
        else:
            A, B = X - center[0], Y - center[1]
            if g.tag == "box":
                local = np.stack([A, B], axis=-1) @ R[:2, :2]
                hit = np.all(abs(local) <= [a + 1e-11, b + 1e-11], axis=-1)
            else:
                hit = A * A + B * B <= a * a + 1e-12
            top = np.where(hit, hi[2], -np.inf)
        beam = name.startswith("limit_frame_beam")
        if beam:
            assert np.allclose(R, np.eye(3))
            ceiling[I] = np.fmin(ceiling[I], lo[2])
        else:
            z[I] = np.maximum(z[I], top)
        if name.startswith("limit_frame_pillar"):
            objects.append(dict(id=name, type="polygon", vertices=poly.round(12).tolist()))
        if name.startswith("L_pile_"):
            objects.append(
                dict(id=name, type="circle", center=center[:2].tolist(), radius=float(a))
            )
        records.append(
            [
                name,
                g.tag,
                *lo,
                *hi,
                np.isfinite(top).sum(),
                X.size if beam else "",
                *center,
                np.arctan2(R[1, 0], R[0, 0]),
            ]
        )
    assert len(records) == 760 and len(objects) == 10
    with open(out / "collisions.csv", "w") as f:
        wr = csv.writer(f)
        wr.writerow(
            "id type xmin ymin zmin xmax ymax zmax center_hits beam_overlap x y z yaw".split()
        )
        wr.writerows(records)
    ref = read(S / "config/reference.yaml")["reference_geometry"]
    assert (
        ref["reference_frame"] == "base"
        and 0 < ref["inscribed_radius"] <= ref["circumscribed_radius"]
    )
    hull = np.asarray(ref["footprint"])
    edge = np.roll(hull, -1, axis=0) - hull
    distances = (hull[:, 0] * edge[:, 1] - hull[:, 1] * edge[:, 0]) / np.linalg.norm(edge, axis=1)
    if not np.isclose(distances.min(), ref["inscribed_radius"]) or not np.isclose(
        np.linalg.norm(hull, axis=1).max(), ref["circumscribed_radius"]
    ):
        raise ValueError("参考半径与凸包不一致")
    common = dict(
        frame_id="map",
        origin=list(origin),
        width=w,
        height=h,
        resolution=r,
        world_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
    )
    field = dict(
        **common,
        world_to_map="identity",
        units="m",
        object_count=len(objects),
        objects=objects,
        robot=dict(
            frame_id="base_link",
            source="URDF base = base_link XY, zero candidate",
            vertices=ref["footprint"],
        )
    )
    if boundary is not None:
        field["boundary"] = boundary
    (out / "field.yaml").write_text(yaml.safe_dump(field))
    clearance = ceiling - z
    data = dict(
        elevation=z,
        ceiling_height=ceiling,
        clearance=clearance,
        valid_mask=np.isfinite(z),
        low_clearance=clearance < ref["size"][2],
    )
    for k, val in data.items():
        np.savetxt(out / (k + ".csv"), val, delimiter=",", fmt="%.10g")
    size = np.array(shape) * r
    meta = dict(
        **common,
        schema_version=1,
        unknown="nan",
        center=(origin + size / 2).tolist(),
        length=size.tolist(),
        layers={k: k + ".csv" for k in data}
    )
    (out / "elevation.yaml").write_text(yaml.safe_dump(meta))
    return data, records


if __name__ == "__main__":
    data, records = generate(Path(sys.argv[1]))
    old = np.loadtxt(C / "maps/elevation.csv", delimiter=",")
    print(
        "known changed",
        np.nansum(abs(old - data["elevation"]) > 1e-6),
        "missing",
        np.isnan(old).sum(),
        "ceiling",
        np.isfinite(data["ceiling_height"]).sum(),
    )
    print(*[i for i in records if i[0].startswith("limit")], sep="\n")
