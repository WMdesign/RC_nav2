"""只读图层，固定色标。最近邻绘制原始栅格。"""

from sample_field import *
from matplotlib import pyplot as plt, colors
from matplotlib.patches import Patch

E = C.parents[1] / "evidence/optimization"
D = E / "O06"


def palette(name):
    t = np.arange(256, dtype=int)
    if name == "Nav2":
        # Humble 发布表先压缩，再按 RViz costmap 查表，0 的背景取自 RViz 配置。
        v = (1 + 97 * (t - 1) // 251) * 255 // 100
        lut = np.stack([v, np.zeros_like(v), 255 - v], 1) / 255
        lut[[0, 253, 254, 255]] = (
            np.array([[31, 40, 56], [0, 255, 255], [255, 0, 255], [112, 137, 134]]) / 255
        )
    else:
        if name == "Bands":
            ramp = ["#eef3f6", "#c7e7e2", "#75c8c1", "#2896af", "#366699", "#253059"]
            lut = np.array([colors.to_rgb(ramp[i]) for i in np.digitize(t, [1, 51, 101, 151, 201])])
        else:
            lut = plt.get_cmap(name)(t / 252)[:, :3].copy()
        lut[253:] = np.array([[255, 142, 38], [210, 26, 80], [129, 119, 166]]) / 255
    return lut


def paint(a, name):
    return palette(name)[a.astype(np.uint8)]


def show(ax, a, name, title, extent, view=None):
    ax.imshow(
        paint(a, name), origin="lower", extent=extent, interpolation="nearest", aspect="equal"
    )
    ax.set(xlabel="X (m)", ylabel="Y (m)", title=title)
    if view:
        ax.set(xlim=view[:2], ylim=view[2:])
    lut = palette(name)
    handles = [
        Patch(color=lut[i], label=l)
        for i, l in [(253, "253 inscribed"), (254, "254 blocked"), (255, "255 unknown")]
    ]
    if name == "Bands":
        handles = [
            Patch(color=lut[i], label=l)
            for i, l in zip(
                [0, 1, 51, 101, 151, 201], ["0", "1-50", "51-100", "101-150", "151-200", "201-252"]
            )
        ] + handles
    else:
        bar = plt.cm.ScalarMappable(
            norm=colors.Normalize(0, 252), cmap=colors.ListedColormap(lut[:253])
        )
        ax.figure.colorbar(bar, ax=ax, shrink=0.78, ticks=[0, 50, 100, 150, 200, 252])
    ax.legend(
        handles=handles,
        ncol=3,
        fontsize=8,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.23),
        frameon=False,
    )


def render(folder, dest):
    dest.mkdir(exist_ok=True, parents=True)
    z = dict(np.load(folder / "layers.npz"))
    m = read(folder.parent / "field.yaml")
    x, y = m["origin"]
    ext = [x, x + m["width"] * m["resolution"], y, y + m["height"] * m["resolution"]]
    a = z["global_costmap"]
    saved = a.copy()
    fig, axs = plt.subplots(2, 2, figsize=(17, 10), layout="constrained")
    for ax, key in zip(axs.flat, ["Nav2", "gray", "viridis", "Bands"]):
        show(ax, a, key, key, ext)
    fig.savefig(dest / "palettes.png", dpi=155)
    old = np.loadtxt(E / "baseline/cells_r07.csv", skiprows=1, delimiter=",", usecols=10).reshape(
        102, 265
    )
    fig, axs = plt.subplots(2, 1, figsize=(14, 14), gridspec_kw={"hspace": 0.38})
    for ax, grid, box, title in zip(
        axs, [old, a], [[-6.75, 6.5, -2.6, 2.5], ext], ["R07 baseline", "Optimized"]
    ):
        show(ax, grid, "viridis", title, box, ext)
    fig.savefig(dest / "before_after.png", dpi=165)
    fig, axs = plt.subplots(2, 2, figsize=(13, 10), layout="constrained")
    for ax, key, view in zip(
        axs.flat,
        ["boundary_soft_inflation", "global_costmap", "obstacle_soft_inflation", "global_costmap"],
        [(-0.8, 1.6, 1.6, 2.85)] * 2 + [(0, 2, -2.78, -1.3)] * 2,
    ):
        show(ax, z[key], "viridis", key, ext, view)
    fig.savefig(dest / "detail.png", dpi=160)
    assert np.array_equal(saved, a)
    shown = np.select([a == 253, a == 254, a == 255], [99, 100, -1], np.floor((98 * a + 126) / 252))
    assert np.array_equal(shown, z["display"])
    print(
        "cells",
        a.size,
        "raw levels",
        len(np.unique(a)),
        "display levels",
        len(np.unique(shown)),
        "errors",
        np.sum(shown != z["display"]),
    )
    print("histogram T, soft, final by band")
    for k in ["terrain_cost", "soft_inflation", "global_costmap"]:
        print(k, np.histogram(z[k], bins=[0, 1, 51, 101, 151, 201, 253, 254, 255, 256])[0])


if __name__ == "__main__":
    render(Path(sys.argv[1]), D)
