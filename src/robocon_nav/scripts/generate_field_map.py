#!/usr/bin/env python3
import math
import os
import yaml

pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
cfg_path = os.path.join(pkg_dir, 'config', 'field_config.yaml')
maps_dir = os.path.join(pkg_dir, 'maps')
os.makedirs(maps_dir, exist_ok=True)

with open(cfg_path, 'r', encoding='utf-8') as f:
    cfg = yaml.safe_load(f)

arena = cfg['arena']
res = float(arena['resolution'])
margin = float(arena['margin'])
ox = arena['x_min'] - margin
oy = arena['y_min'] - margin
width = int(round((arena['x_max'] - arena['x_min'] + 2 * margin) / res))
height = int(round((arena['y_max'] - arena['y_min'] + 2 * margin) / res))

# 默认全黑（0 = 障碍/场外边界），先把 14m x 6m 场内涂白（254 = 空闲）
grid = bytearray([0] * (width * height))

def set_cell(x, y, val):
    px = int(math.floor((x - ox) / res))
    py = height - 1 - int(math.floor((y - oy) / res))
    if 0 <= px < width and 0 <= py < height:
        grid[py * width + px] = val

def fill_box(x0, x1, y0, y1, val):
    ix0 = max(0, int(math.floor((x0 - ox) / res)))
    ix1 = min(width - 1, int(math.ceil((x1 - ox) / res)))
    iy0 = max(0, int(math.floor((y0 - oy) / res)))
    iy1 = min(height - 1, int(math.ceil((y1 - oy) / res)))
    for iy in range(iy0, iy1 + 1):
        py = height - 1 - iy
        row_offset = py * width
        for ix in range(ix0, ix1 + 1):
            grid[row_offset + ix] = val

def fill_circle(cx, cy, r, val):
    ix0 = max(0, int(math.floor((cx - r - ox) / res)))
    ix1 = min(width - 1, int(math.ceil((cx + r - ox) / res)))
    iy0 = max(0, int(math.floor((cy - r - oy) / res)))
    iy1 = min(height - 1, int(math.ceil((cy + r - oy) / res)))
    r2 = r * r
    for iy in range(iy0, iy1 + 1):
        y = oy + (iy + 0.5) * res
        py = height - 1 - iy
        row_offset = py * width
        for ix in range(ix0, ix1 + 1):
            x = ox + (ix + 0.5) * res
            if (x - cx) ** 2 + (y - cy) ** 2 <= r2:
                grid[row_offset + ix] = val

# 1. 涂白 14m x 6m 场地内部
fill_box(arena['x_min'], arena['x_max'], arena['y_min'], arena['y_max'], 254)

# 2. 涂黑各障碍物禁区（绕桩立柱与限高架仅涂黑柱体）
for obs in cfg['obstacles'].values():
    for s in obs.get('shapes', []):
        if s['kind'] == 'box':
            fill_box(s['cx'] - s['sx'] / 2, s['cx'] + s['sx'] / 2,
                     s['cy'] - s['sy'] / 2, s['cy'] + s['sy'] / 2, 0)
        elif s['kind'] == 'circle':
            fill_circle(s['cx'], s['cy'], s['r'], 0)

pgm_path = os.path.join(maps_dir, 'robocon_field.pgm')
with open(pgm_path, 'wb') as f:
    f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
    f.write(grid)

yaml_path = os.path.join(maps_dir, 'robocon_field.yaml')
map_meta = {
    'image': 'robocon_field.pgm',
    'mode': 'trinary',
    'resolution': res,
    'origin': [ox, oy, 0.0],
    'negate': 0,
    'occupied_thresh': 0.65,
    'free_thresh': 0.25,
}
with open(yaml_path, 'w', encoding='utf-8') as f:
    yaml.safe_dump(map_meta, f, sort_keys=False)

print(f'已生成地图: {pgm_path} ({width}x{height}, res={res}m)')
