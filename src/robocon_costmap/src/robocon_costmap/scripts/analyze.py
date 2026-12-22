"""与生产代码相互独立的全图位移枚举，及固定世界坐标的截面。"""

from sample_field import *
import matplotlib.pyplot as plt
from scipy.ndimage import distance_transform_edt

E = C.parents[1] / "evidence/optimization"
D = E / "O05"


def validate(d):
    a = dict(np.load(d / "layers.npz"))
    cfg = read(d / "options.yaml")
    R, k = cfg["soft_radius_m"], cfg["soft_decay_per_m"]
    t = a["terrain_cost"].astype(int)
    r = read(d.parent / "field.yaml")["resolution"]
    ri = read(S / "config/reference.yaml")["reference_geometry"]["inscribed_radius"]
    dt = distance_transform_edt((t == 0) | (t == 255)) * r
    dm = distance_transform_edt(a["obstacle_mask"] == 0) * r
    db = distance_transform_edt(a["boundary_mask"] == 0) * r
    soft = np.zeros_like(t, float)
    near = soft.copy()
    n = int(np.ceil(R / r))
    pad = np.pad(np.where(t <= 252, t, 0), (n, n))
    # 逐个位移平移整图。最近源有多个时选其中最高者，给最近源法最有利的比较。
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            distance = np.hypot(i, j) * r
            if distance > R + 1e-12:
                continue
            v = pad[n + i : n + i + t.shape[0], n + j : n + j + t.shape[1]] * np.exp(-k * distance)
            np.maximum(soft, v, out=soft)
            np.maximum(near, v, out=near, where=abs(dt - distance) < 1e-10)

    def hardsoft(x):
        return np.where(
            x <= cfg["hard_radius_m"] + 1e-12,
            np.floor(252 * np.exp(-cfg["hard_decay_per_m"] * np.maximum(x - ri, 0))),
            0,
        )

    h = np.minimum(db, dm)
    code = np.where(h == 0, 254, np.where(h <= ri, 253, 0))
    answer = np.where(
        code,
        code,
        np.where(t == 255, 255, np.maximum.reduce([t, np.floor(soft), hardsoft(db), hardsoft(dm)])),
    )
    err = {}
    for key, v in [
        ("soft_inflation", np.floor(soft)),
        ("obstacle_soft_inflation", hardsoft(dm)),
        ("boundary_soft_inflation", hardsoft(db)),
        ("global_costmap", answer),
    ]:
        err[key] = (a[key] != v).sum()
    print(
        d.parent.name,
        d.name,
        err,
        "nearest loses",
        np.sum(np.floor(soft) > np.floor(near)),
        "peak loss",
        np.max(np.floor(soft) - np.floor(near)),
        flush=True,
    )
    assert not sum(err.values())


def sections(d):
    a = dict(np.load(d / "layers.npz"))
    m = read(d.parent / "field.yaml")
    y, x = np.indices(a["elevation"].shape)
    r = m["resolution"]
    X, Y = m["origin"][0] + (x + 0.5) * r, m["origin"][1] + (y + 0.5) * r
    arr = dict(
        x=x,
        y=y,
        world_x=X,
        world_y=Y,
        terrain_cost=a["terrain_cost"],
        terrain_distance=a["terrain_distance"],
        obstacle_distance=a["obstacle_distance"],
        terrain_soft_cost=a["soft_inflation"],
        obstacle_soft_cost=a["obstacle_soft_inflation"],
        boundary_distance=a["boundary_distance"],
        boundary_soft_cost=a["boundary_soft_inflation"],
        hard_cost=a["hard_inflation"],
        final_cost=a["global_costmap"],
    )
    np.savetxt(
        D / "cells.csv",
        np.column_stack([v.ravel() for v in arr.values()] + [a["display"].ravel()]),
        delimiter=",",
        header=",".join(arr) + ",display",
        comments="",
        fmt="%.8g",
    )
    fig, axes = plt.subplots(4, 2, figsize=(14, 11), layout="constrained")
    lines = [
        ("Post", Y, X, 4.2, -2.52, -1.32),
        ("Pair", X, Y, -2, 3.55, 5.75),
        ("Frame", X, Y, -1.60, 0.05, 1.92),
        ("High wall", X, Y, 2, 1.25, 2.75),
        ("Stairs", X, Y, -2, -5.1, -3.55),
        ("Ramp", Y, X, -6.2, -2, -0.15),
        ("Boundary", Y, X, 1.2, 1.4, 2.98),
    ]
    for ax, (title, u, v, c, l, h) in zip(axes.flat, lines):
        mask = (abs(v - c - 0.0000001) < r / 2) & (u >= l) & (u <= h)
        assert mask.sum() > 10
        np.savetxt(
            D / (title.replace(" ", "_") + ".csv"),
            np.column_stack([b[mask] for b in arr.values()]),
            delimiter=",",
            header=",".join(arr),
            comments="",
            fmt="%.9g",
        )
        for key, color in zip(
            [
                "terrain_cost",
                "terrain_soft_cost",
                "obstacle_soft_cost",
                "boundary_soft_cost",
                "hard_cost",
                "final_cost",
            ],
            ["#75828a", "#cb642c", "#12856f", "#9261bb", "#cc2856", "#122641"],
        ):
            ax.step(
                u[mask],
                arr[key][mask],
                where="mid",
                color=color,
                lw=1.3,
                label=key,
                ls="--" if key == "final_cost" else "-",
            )
        ax.set(
            title=title + "  |  " + ("Y" if u is X else "X") + " = %.4f m" % v[mask][0],
            ylim=(-5, 263),
            xlabel=("X" if u is X else "Y") + " (m)",
        )
        ax.grid(alpha=0.2)
    axes[-1, -1].axis("off")
    axes[-1, -1].legend(*axes[0, 0].get_legend_handles_labels(), loc="center", ncol=2)
    fig.savefig(D / "profiles.png", dpi=155)


def maps(dirs, keys, name, limits):
    fig, axes = plt.subplots(
        len(dirs), len(keys), figsize=(14, 2.7 * len(dirs)), layout="constrained"
    )
    for row, d in enumerate(dirs):
        z = np.load(d / "layers.npz")
        m = read(d.parent / "field.yaml")
        x, y = m["origin"]
        for ax, k, lim in zip(axes[row], keys, limits):
            im = ax.imshow(
                z[k],
                extent=[x, x + m["resolution"] * m["width"], y, y + m["resolution"] * m["height"]],
                origin="lower",
                interpolation="nearest",
                cmap="viridis",
                vmin=0,
                vmax=0.36 if k == "elevation" else 254,
            )
            ax.set(
                xlabel="X (m)",
                ylabel="Y (m)",
                title=d.parent.name + " m    " + d.name + "   " + k,
                xlim=lim[:2],
                ylim=lim[2:],
            )
            fig.colorbar(im, ax=ax, shrink=0.7)
    fig.savefig(D / name, dpi=145)


if __name__ == "__main__":
    for d in sorted(D.glob("0.*/*/summary.csv")):
        validate(d.parent)
    conf = read(C / "config/optimized.yaml")
    main = D / str(conf["map_geometry"]["resolution"])
    sections(main / sys.argv[1])
    maps(
        [D / s / "A" for s in ["0.05", "0.025", "0.02"]],
        ["elevation", "global_costmap", "terrain_cost"],
        "resolutions.png",
        [(0.1, 1.9, -2.7, -1.35), (0.1, 1.9, -2.7, -1.35), (3.6, 6.4, 1.1, 2.65)],
    )
    maps(
        [main / n for n in "ABCDE"],
        ["soft_inflation", "global_costmap"],
        "parameters.png",
        [(-3.6, 0.1, -2.6, -0.9), (-3.6, 0.1, -2.6, -0.9)],
    )
