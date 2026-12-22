from sample_field import *
import matplotlib.pyplot as plt

E = C.parents[1] / "evidence/optimization"
O = E / "O03"
a = dict(np.load(O / "layers.npz"))
old = np.loadtxt(C / "maps/elevation.csv", delimiter=",")


def columns(path, idx):
    return np.loadtxt(path, delimiter=",", skiprows=1, usecols=idx).T.reshape(-1, *old.shape)


t, h, f = columns(E / "baseline/cells_r07.csv", [4, 9, 10])
step, slope, rough, score = columns(E.parent / "cells.csv", [5, 6, 7, 11])
Y, X = np.indices(old.shape)
x, y = X * 0.05 - 6.725, Y * 0.05 - 2.575
roi = (x > 0.25) & (x < 1.75) & (y < -1.25)
layers = dict(
    x=x,
    y=y,
    old_z=old,
    old_step=step,
    old_slope=slope,
    old_rough=rough,
    old_score=score,
    old_T=t,
    old_hard=h,
    old_final=f,
    **a
)
np.savetxt(
    O / "roi.csv",
    np.column_stack([v[roi] for v in layers.values()]),
    delimiter=",",
    header=",".join(layers),
    comments="",
    fmt="%.9g",
)
for k, v in layers.items():
    bad = ~np.isfinite(v)
    if k in ["old_T", "old_final", "terrain_cost", "global_costmap"]:
        bad |= v == 255
    print(k, roi.sum(), (bad & roi).sum(), (~bad & roi).sum())
fig, axes = plt.subplots(2, 4, figsize=(14, 7), layout="constrained")
for ax, k, m in zip(
    axes.flat,
    [
        "old_z",
        "old_step",
        "old_T",
        "old_final",
        "elevation",
        "ceiling_height",
        "terrain_cost",
        "global_costmap",
    ],
    [0.36, 0.36, 254, 254] * 2,
):
    z = layers[k].copy()
    z[z == 255] = np.nan
    cm = plt.get_cmap("viridis").copy()
    cm.set_bad("#d3634d" if k != "ceiling_height" else "#dae6ed")
    im = ax.imshow(
        z,
        origin="lower",
        extent=[-6.75, 6.5, -2.6, 2.5],
        interpolation="nearest",
        cmap=cm,
        vmin=0,
        vmax=m,
    )
    ax.set(xlim=(0.25, 1.75), ylim=(-2.6, -1.25), title=k, xlabel="X (m)", ylabel="Y (m)")
    fig.colorbar(im, ax=ax, shrink=0.56)
fig.savefig(O / "roi.png", dpi=150)
fig, ax = plt.subplots(figsize=(13, 5), layout="constrained")
ax.imshow(
    a["elevation"],
    extent=[-6.75, 6.5, -2.6, 2.5],
    origin="lower",
    interpolation="nearest",
    cmap="Blues",
)
for name, T, g in walk(ET.parse(S / "worlds/ROBOCON2027.world").find("world"), np.eye(4)):
    if g.tag == "box":
        u, v, _ = vec(g.findtext("size")) / 2
        xy = np.array([[-u, -v], [u, -v], [u, v], [-u, v], [-u, -v]]) @ T[:2, :2].T + T[:2, 3]
        ax.plot(*xy.T, color="tomato" if "limit" in name else "#1c556e", lw=0.5)
    elif g.tag == "mesh":
        pts, faces = mesh(g)
        ax.triplot(*(pts @ T[:3, :3].T + T[:3, 3])[:, :2].T, faces, lw=0.1, color="teal")
    else:
        ax.add_patch(plt.Circle(T[:2, 3], float(g.findtext("radius")), color="tomato"))
ax.set(
    xlabel="World X (m)", ylabel="Y (m)", title="760 collisions | red = frame + posts | teal = mesh"
)
fig.savefig(O / "projection.png", dpi=160)
