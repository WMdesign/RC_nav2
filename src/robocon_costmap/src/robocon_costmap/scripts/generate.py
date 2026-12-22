from sample_field import *


def prepare(out, cfg):
    geo = cfg["map_geometry"]
    r = geo["resolution"]
    b = cfg["boundary"]
    bounds = np.array(b)
    pads = np.array(
        [[geo["padding_" + s] for s in pair] for pair in [("left", "bottom"), ("right", "top")]]
    )
    if not np.isfinite(pads).all() or pads.min() < 0 or not np.isfinite(r) or r <= 0:
        raise ValueError("invalid grid")
    # 留白向上取整为整格，整个比赛区域的采样相位不随留白改变。
    margin = np.ceil(pads / r - 1e-10).astype(int)
    origin = bounds.min(0) - margin[0] * r
    shape = np.ceil(np.ptp(bounds, axis=0) / r - 1e-10).astype(int) + margin.sum(0)
    if margin.min() < 1:
        raise ValueError("至少留一格以容纳外部禁行种子")
    result = generate(out, r, origin.tolist(), shape.tolist(), b)
    (out / "parameters.yaml").write_text(yaml.safe_dump(cfg))
    return result


if __name__ == "__main__":
    prepare(
        Path(sys.argv[1]), read(sys.argv[2] if len(sys.argv) > 2 else C / "config/optimized.yaml")
    )
