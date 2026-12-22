from replay import *
from generate import prepare
import matplotlib.pyplot as plt

d = C.parents[1] / "evidence/optimization/O04"
rclpy.init()
fig, axs = plt.subplots(3, 2, figsize=(14, 10), layout="constrained")
for row, pad in enumerate([0, 0.5, 1.0]):
    cfg = read(C / "config/optimized.yaml")
    cfg["map_geometry"]["resolution"] = 0.05
    for k in cfg["map_geometry"]:
        if k.startswith("padding"):
            cfg["map_geometry"][k] = pad
    out = d / str(pad)
    if not row:
        from sample_field import generate

        a, _ = generate(out, boundary=cfg["boundary"])
    else:
        a, _ = prepare(out, cfg)
    if not row:
        base = a["elevation"]
    n = int(pad / 0.05)
    assert np.allclose(base, a["elevation"][n : n + 102, n : n + 265])
    z, res = replay(out, out, cfg["inflation"])
    b = z["boundary_mask"]
    assert (b == 0).sum() == 27030 and (z["global_costmap"][b == 1] == 254).all()
    print(pad, [(z["hard_inflation"] == c).sum() for c in [253, 254]], b.sum())
    for ax, k in zip(axs[row], ["boundary_mask", "global_costmap"]):
        ax.imshow(
            z[k],
            origin="lower",
            extent=[-6.75 - pad, 6.50 + pad, -2.60 - pad, 2.5 + pad],
            interpolation="nearest",
            vmin=0,
            vmax=1 if k == "boundary_mask" else 255,
            cmap="viridis",
        )
        ax.set(
            xlim=(-7.75, 7.5),
            ylim=(-3.6, 3.5),
            title=f"{k} | {pad} m",
            xlabel="X (m)",
            ylabel="Y (m)",
        )
fig.savefig(d / "padding.png", dpi=145)
rclpy.shutdown()
