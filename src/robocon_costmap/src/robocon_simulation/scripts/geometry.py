"""URDF 关节正运动学。只分析离线包络，禁止用它驱动差速模型。"""

import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np, yaml, sys
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

P = Path(__file__).resolve().parents[1]
R = P / "robots/reference_robot"


def vec(s):
    return np.fromstring(s, sep=" ")


def pose(node):
    t = np.eye(4)
    if node is not None:
        t[:3, 3] = vec(node.get("xyz", "0 0 0"))
        t[:3, :3] = Rotation.from_euler("xyz", vec(node.get("rpy", "0 0 0"))).as_matrix()
    return t


def vertices(m):
    # 二进制 STL 每面 50 字节。先用 URDF scale 转为米，再施加刚体变换。
    path = R / m.get("filename")
    count = int(np.fromfile(path, "<u4", 1, offset=80)[0])
    assert path.stat().st_size == 84 + 50 * count
    a = np.fromfile(path, [("n", "<3f4"), ("v", "<9f4"), ("attr", "<u2")], offset=84)
    return a["v"].reshape(-1, 3) * vec(m.get("scale", "1 1 1"))


def forward(root, angles):
    frames = {"base": np.eye(4)}
    for j in root.findall("joint"):
        child = j.find("child").get("link")
        axis = vec(j.find("axis").get("xyz"))
        q = angles[["hip", "thigh", "calf"].index(child.split("_")[1])]
        if child[1] == "R" and child.endswith("hip"):
            q = -q
        assert float(j.find("limit").get("lower")) <= q <= float(j.find("limit").get("upper"))
        rot = np.eye(4)
        rot[:3, :3] = Rotation.from_rotvec(axis * q).as_matrix()
        frames[child] = frames[j.find("parent").get("link")] @ pose(j.find("origin")) @ rot
    return frames


def contour(v):
    xy = v[:, :2]
    h = ConvexHull(xy)
    assert np.all(h.equations[:, 2] < 0), "原点不在凸包内部"
    a = xy[h.vertices]
    d = np.roll(a, -1, axis=0) - a
    # 最近点在直线上投影后截到线段端点，适用于非中心原点。
    t = np.clip(-(a * d).sum(1) / (d * d).sum(1), 0, 1)
    return dict(
        inscribed_radius=float(np.linalg.norm(a + t[:, None] * d, axis=1).min()),
        circumscribed_radius=float(np.linalg.norm(a, axis=1).max()),
        footprint=a.tolist(),
        size=np.ptp(v, axis=0).tolist(),
        low=v.min(0).tolist(),
        high=v.max(0).tolist(),
    )


def main(out):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    root = ET.parse(R / "robot.urdf")
    poses = yaml.safe_load((P / "config/poses.yaml").read_text())
    stats = {}
    fig, axs = plt.subplots(1, 3, figsize=(14, 5), constrained_layout=True)
    for kind in ["collision", "visual"]:
        links = {}
        for link in root.findall("link"):
            pts = []
            for m in link.findall(kind):
                T = pose(m.find("origin"))
                pts.append(vertices(m.find("geometry/mesh")) @ T[:3, :3].T + T[:3, 3])
            links[link.get("name")] = np.vstack(pts)
        for name, q in poses.items():
            frames = forward(root, q)
            groups = {k: v @ frames[k][:3, :3].T + frames[k][:3, 3] for k, v in links.items()}
            for label, v in [("body", groups["base"]), (name, np.vstack(list(groups.values())))]:
                key = kind + "_" + label
                if key in stats:
                    continue
                s = stats[key] = contour(v)
                print(
                    key,
                    s["size"],
                    s["inscribed_radius"],
                    s["circumscribed_radius"],
                    len(s["footprint"]),
                )
                if name != "zero":
                    continue
                if label == "zero":
                    (out / (kind + "_bounds.yaml")).write_text(
                        yaml.safe_dump(
                            {k: [u.min(0).tolist(), u.max(0).tolist()] for k, u in groups.items()}
                        )
                    )
                if kind == "visual" and label == "body":
                    continue
                ax = axs[0 if label == "body" else 1 if kind == "collision" else 2]
                ax.scatter(*v[::14, :2].T, s=0.04, c="#356786", rasterized=True)
                a = np.array(s["footprint"] + [s["footprint"][0]])
                ax.plot(*a.T, color="#088671", lw=1.5)
                for r, c in [
                    (0.07, "gray"),
                    (s["inscribed_radius"], "#d45420"),
                    (s["circumscribed_radius"], "#6855af"),
                ]:
                    ax.add_patch(plt.Circle((0, 0), r, fill=False, color=c, label=f"{r:.4f} m"))
                ax.axhline(0, lw=0.5)
                ax.axvline(0, lw=0.5)
                ax.plot(0, 0, "k+")
                ax.set(xlabel="base X (m)", ylabel="Y (m)", aspect="equal", title=key)
                ax.legend(fontsize=8, loc="upper right")
    fig.savefig(out / "geometry.png", dpi=155)
    (out / "poses.yaml").write_text(yaml.safe_dump(stats))
    s = stats["collision_zero"]
    (P / "config/reference.yaml").write_text(
        yaml.safe_dump(
            dict(
                reference_geometry=dict(
                    reference_frame="base", pose="zero", status="candidate", **s
                )
            ),
            sort_keys=False,
        )
    )


if __name__ == "__main__":
    main(Path(sys.argv[1]))
