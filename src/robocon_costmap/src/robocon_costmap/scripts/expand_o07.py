"""按 O06 的实际采样范围扩图，保留已有观测，新增部分统一无观测。"""
from sample_field import C, read, np, yaml


def expand():
    src = C / "maps/optimized"
    dst = C / "maps/optimized_o07"
    cfg = read(C / "config/optimized_o07.yaml")
    base = read(C / "config/optimized.yaml")
    meta = read(src / "elevation.yaml")
    field = read(src / "field.yaml")
    q = meta["resolution"]
    bounds = np.array(base["boundary"])
    origin = np.array(meta["origin"])
    shape = np.array([meta["width"], meta["height"]])
    if (field["boundary"] != base["boundary"] or field["world_to_map"] != "identity"
            or q != base["map_geometry"]["resolution"]
            or any(meta[k] != field[k] for k in
                   ("resolution", "frame_id", "origin", "width", "height", "world_sha256"))):
        raise ValueError("原始地图与场地不一致")
    # 格心采样相位不变。按原点与实际场地线求四侧现有余量，不假定对称。
    pad = cfg["padding_m"]
    old = np.array([bounds.min(0)-origin, origin+shape*q-bounds.max(0)])
    delta = (pad-old)/q
    if (not np.isfinite(delta).all() or np.any(delta < -1e-9)
            or not np.allclose(delta, np.rint(delta), atol=1e-9, rtol=0)):
        raise ValueError("新增留白必须是非负整格数")
    extra = np.rint(delta).astype(int)
    size = shape + extra.sum(0)
    new = origin - extra[0]*q
    for doc in [field, meta]:
        doc.update(origin=new.tolist(), width=int(size[0]), height=int(size[1]))
    meta.update(length=(size*q).tolist(), center=(new+size*q/2).tolist())
    dst.mkdir(exist_ok=True)
    for layer, filename in meta["layers"].items():
        data = np.loadtxt(src / filename, delimiter=",")
        if data.shape != tuple(shape[::-1]):
            raise ValueError(layer)
        fill = 0 if layer in ("valid_mask", "low_clearance") else np.nan
        expanded = np.pad(data, extra.T[::-1], constant_values=fill)
        np.savetxt(dst / filename, expanded, fmt="%.10g", delimiter=",")
    effective = dict(resolution=q, padding_left=pad, padding_right=pad,
                     padding_bottom=pad, padding_top=pad)
    params = dict(boundary=base["boundary"], map_geometry=effective,
                  base_map_geometry=base["map_geometry"])
    for name, doc in [("field", field), ("elevation", meta), ("parameters", params)]:
        (dst / (name+".yaml")).write_text(yaml.safe_dump(doc))
    print(dst, "origin", new, "size", size, "old_padding_m", old, "added_cells", extra)


if __name__ == "__main__":
    expand()
