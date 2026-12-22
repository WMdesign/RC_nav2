"""在同一静态输入下调用 O07 的六路同帧重放，并保存未压缩精度的图层。"""
import sys
import yaml
from replay import C, read, replay, rclpy, Path, np


def run(root):
    base = read(C / "config/optimized.yaml")["inflation"]
    soft = read(C / "config/optimized_o07.yaml")["inflation"]
    folder = C / "maps/optimized_o07"
    rclpy.init()
    try:
        for group, d in zip(("O07", "A", "B", "C"), (0., .1, .2, .3)):
            cfg = {**base, **soft, "boundary.outward_offset": d}
            out = root / group
            if out.exists():
                raise FileExistsError("请用新目录保存四组数据")
            layers, _ = replay(folder, out, cfg, 100, 10)
            (out / "options.yaml").write_text(yaml.safe_dump(cfg))
            (out / "field.yaml").write_bytes((folder / "field.yaml").read_bytes())
            if d == 0:
                with np.load(root / "freeze/C/layers.npz") as ref:
                    assert set(ref.files) == set(layers)
                    for k, v in layers.items():
                        np.testing.assert_array_equal(v, ref[k], err_msg=k)
                print("d=0 matches frozen O07, all layers", flush=True)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    run(Path(sys.argv[1]).resolve())
