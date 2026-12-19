#!/usr/bin/env python3
import os
import yaml

WIDTH = 400
HEIGHT = 400
RES = 0.05
ORIGIN_X = -10.0
ORIGIN_Y = -10.0
FREE = 254
LETHAL = 0


def main():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    maps_dir = os.path.join(pkg_dir, "maps")
    os.makedirs(maps_dir, exist_ok=True)

    grid = bytearray([FREE] * (WIDTH * HEIGHT))
    categories = {}

    def set_cell(gx, gy, category):
        if 0 <= gx < WIDTH and 0 <= gy < HEIGHT:
            py = HEIGHT - 1 - gy
            idx = py * WIDTH + gx
            if grid[idx] != LETHAL:
                grid[idx] = LETHAL
                categories[category] = categories.get(category, 0) + 1

    # 1. Outer arena border walls (1-cell closed ring immediately outside [-7.0, 7.0] x [-3.0, 3.0])
    #    Playable interior: gx in [60, 339], gy in [140, 259] (14.0 m x 6.0 m)
    for gy in range(139, 261):
        set_cell(59, gy, "arena_border")
        set_cell(340, gy, "arena_border")
    for gx in range(59, 341):
        set_cell(gx, 139, "arena_border")
        set_cell(gx, 260, "arena_border")

    # 2. high_wall_00: x in [1.96, 2.04], y in [1.60, 2.40]
    for gy in range(232, 248):
        for gx in range(239, 241):
            set_cell(gx, gy, "high_wall_00")

    # 3. limit_frame_pillar_0..3 (0.04 x 0.04 m, 1 cell each, keeping 0.80 x 0.80 m opening clear)
    for gx, gy in [(228, 168), (211, 168), (228, 151), (211, 151)]:
        set_cell(gx, gy, "limit_frame_pillars")

    # 4. platform_08 ground-facing 0.36 m cliffs (top: x in [-5.44, -4.64], y in [-2.40, -1.60],
    #    interior gx in [91, 106], gy in [152, 167]). Keep East stairs side (gx=107) completely open.
    for gx in range(90, 107):
        set_cell(gx, 168, "platform_08_cliffs")
        set_cell(gx, 151, "platform_08_cliffs")
    for gy in range(151, 169):
        set_cell(90, gy, "platform_08_cliffs")

    # 5. platform_09 ground-facing 0.36 m cliffs (top: x in [-6.60, -5.80], y in [-2.40, -1.60],
    #    interior gx in [68, 83], gy in [152, 167]). Keep North ramp_10 side (gy=168) completely open.
    for gx in range(67, 85):
        set_cell(gx, 151, "platform_09_cliffs")
    for gy in range(151, 168):
        set_cell(67, gy, "platform_09_cliffs")
        set_cell(84, gy, "platform_09_cliffs")

    pgm_path = os.path.join(maps_dir, "field_lethal_prior.pgm")
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
        f.write(grid)

    yaml_path = os.path.join(maps_dir, "field_lethal_prior.yaml")
    meta = {
        "image": "field_lethal_prior.pgm",
        "mode": "trinary",
        "resolution": RES,
        "origin": [ORIGIN_X, ORIGIN_Y, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    with open(yaml_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    total_lethal = sum(1 for v in grid if v == LETHAL)
    print(f"Generated: {pgm_path} ({WIDTH}x{HEIGHT}, res={RES}m, origin=({ORIGIN_X}, {ORIGIN_Y}))")
    print(f"Generated: {yaml_path}")
    print(f"Total lethal cells: {total_lethal}")
    for k, v in categories.items():
        print(f"  - {k}: {v}")


if __name__ == "__main__":
    main()
