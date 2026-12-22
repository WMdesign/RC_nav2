"""三组使用同一套已编译节点、同一调试等级，B 只临时使用新图。"""
from replay import C, read, replay, rclpy, Path, np
import yaml
import sys


def run(root):
    root.mkdir(parents=True, exist_ok=True)
    base = read(C / "config/optimized.yaml")["inflation"]
    extra = read(C / "config/optimized_o07.yaml")["inflation"]
    rclpy.init()
    try:
        for group in "ABC":
            folder = C / "maps" / ("optimized" if group == "A" else "optimized_o07")
            cfg = {**base, **extra} if group == "C" else base
            out = root / group
            if (out/"frames.csv").exists():
                raise FileExistsError("请选择新的证据目录")
            layers, _ = replay(folder, out, cfg, 100, 10)
            (out/"options.yaml").write_text(yaml.safe_dump(cfg))
            (out/"field.yaml").write_bytes((folder/"field.yaml").read_bytes())
            if group == "A":
                with np.load(C.parents[1]/"evidence/O07/freeze/layers.npz") as ref:
                    for k in ref.files:
                        np.testing.assert_array_equal(layers[k], ref[k], err_msg=k)
                print("A matches frozen O06, all layers", flush=True)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    run(Path(sys.argv[1]).resolve())
