from replay import *
from generate import prepare
import yaml


def run(folder, mode, res=None):
    plan = read(C / "config/experiments.yaml")
    folder.mkdir(exist_ok=True, parents=True)
    rclpy.init()
    for r in (plan["resolutions"] if mode == "resolution" else [res]):
        cfg = read(C / "config/optimized.yaml")
        cfg["map_geometry"]["resolution"] = r
        d = folder / str(r)
        data, rec = prepare(d, cfg)
        for name, (R, k) in plan["sweep"].items():
            if (name == "A") != (mode == "resolution"):
                continue
            options = cfg["inflation"].copy()
            options.update(soft_radius_m=R, soft_decay_per_m=k)
            out = d / name
            z, result = replay(d, out, options, plan["frames"], plan["warm"])
            (out / "options.yaml").write_text(yaml.safe_dump(options))
            t = z["terrain_cost"]
            m = z["obstacle_mask"]
            b = z["boundary_mask"]
            s = z["soft_inflation"]
            h = z["hard_inflation"]
            y, x = np.indices(t.shape)
            ox, oy = read(d / "field.yaml")["origin"]
            x = ox + (x + 0.5) * r
            y = oy + (y + 0.5) * r
            # 以四根柱的栅格外边界对比原 SDF 平面边线。另统计高墙的采样宽度。
            err = []
            for i in rec:
                if i[0].startswith("limit_frame_pillar"):
                    hit = (abs(x - i[10]) < 0.1) & (abs(y - i[11]) < 0.1) & (m == 1)
                    edges = [
                        x[hit].min() - r / 2,
                        y[hit].min() - r / 2,
                        x[hit].max() + r / 2,
                        y[hit].max() + r / 2,
                    ]
                    err.extend(abs(np.array(edges) - np.array(i)[[2, 3, 5, 6]].astype(float)))
                    assert np.all(z["obstacle_soft_inflation"][hit] == 252)
            wall = (abs(y - 2) < 0.04) & (abs(x - 2) < 0.2) & (z["elevation"] > 0.29)
            width = np.ptp(x[wall]) + r
            assert not h[(abs(x - 2) < 0.4) & (abs(y - 2) < 0.1)].any()
            assert (z["global_costmap"][b == 1] == 254).all()
            assert (z["global_costmap"] >= t)[t <= 252].all()
            inside = (b == 0) & (t != 255)
            grad = np.hypot(*np.gradient(s.astype(float), r))
            metrics = dict(
                m_per_cell=r,
                group=name,
                R=R,
                k=k,
                cells=t.size,
                valid_m2=inside.sum() * r * r,
                unknown_m2=(z["global_costmap"] == 255).sum() * r * r,
                center_hits=sum(i[8] > 0 for i in rec),
                posts=4,
                post_edge_mae_m=np.mean(err),
                wall_width_m=width,
                terrain_sources=((t > 0) & (t < 253)).sum(),
                terrain_peak=t[t < 253].max(),
                soft_levels=len(np.unique(s)),
                gradient_mean_per_m=grad[inside].mean(),
                soft_mass_m2=s[inside].sum() * r * r / 252,
                raw_bytes=t.size,
                debug_bytes=t.size * 4 * 13,
                hard253=(h == 253).sum(),
                hard254=(h == 254).sum(),
                lifted=((s > t) & inside).sum(),
            )
            metrics.update(
                zip(
                    "width height unknown peak_RSS_KiB core_mean core_p50 core_p95 core_max ros_mean ros_p50 ros_p95 ros_max".split(),
                    result,
                )
            )
            with (out / "summary.csv").open("w") as f:
                w = csv.DictWriter(f, metrics.keys())
                w.writeheader()
                w.writerow(metrics)
            print(metrics, flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    run(Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else None)
