"""从指定的 SDF 碰撞体与两份 dog27 模型提取仿真配置。运行时不依赖这些外部文件。"""
from pathlib import Path
import hashlib
import xml.etree.ElementTree as ET
import numpy as np
import yaml

pkg = Path(__file__).resolve().parents[1]
world = Path.home()/'learn/AstraNav_ws/src/astra_simulation/worlds/robocon2027/ROBOCON2027.world'
assets = Path.home()/'27map/quadruped_control/assets'
meta = yaml.safe_load((pkg/'maps/elevation.yaml').read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def pose(el):
    p = el.find('pose')
    if p is None:
        return np.eye(3)
    x, y, z, roll, pitch, yaw = map(float, p.text.split())
    assert not p.attrib and roll == pitch == 0
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0., 0., 1.]])


assert digest(world) == meta['world_sha256'] and meta['world_to_map'] == 'identity'
model = ET.parse(world).find(".//model[@name='robocon2027_field']")
objects = []
for link in model.findall('link'):
    for col in link.findall('collision'):
        name = col.get('name')
        if not name.startswith(('L_pile_', 'limit_frame_pillar_')):
            continue
        trans = pose(model) @ pose(link) @ pose(col)
        if name.startswith('L_pile_'):
            r = float(col.findtext('geometry/cylinder/radius'))
            objects.append(dict(id=name, type='circle', center=trans[:2, 2].tolist(), radius=r))
        else:
            w, h, _ = np.fromstring(col.findtext('geometry/box/size'), sep=' ')/2
            v = np.array([[-w,-h,1], [w,-h,1], [w,h,1], [-w,h,1]])
            objects.append(dict(id=name, type='polygon', vertices=(v@trans.T)[:, :2].round(12).tolist()))
assert len(objects) == 10


def hull(points):
    # 单调链求固定躯干各碰撞盒投影的凸包，前伸盒保留偏置。
    points = sorted(set(points))
    def chain(seq):
        out = []
        for p in seq:
            while len(out) >= 2:
                a, b = out[-2:]
                if (b[0]-a[0])*(p[1]-a[1]) > (b[1]-a[1])*(p[0]-a[0]):
                    break
                out.pop()
            out.append(p)
        return out[:-1]
    return [list(p) for p in chain(points)+chain(points[::-1])]


models, footprints = {}, []
for name in ['black', 'blackW']:
    folder = assets/'robots'/name/'mujoco'
    path = folder/(name+'_description.xml')
    includes = [el.get('file') for el in ET.parse(folder/'scene_dog27.xml').findall('include')]
    assert path.name in includes and '../../../maps/robocon2027/ROBOCON2027.xml' in includes
    models[str(path.relative_to(assets))] = digest(path)
    points = []
    for g in ET.parse(path).findall(".//body[@name='trunk']/geom"):
        if g.get('contype') == '0':
            continue
        assert g.get('type') == 'box' and not set(g.attrib)&{'quat','euler','axisangle','xyaxes','zaxis'}
        x,y,z = map(float, g.get('pos').split())
        a,b,c = map(float, g.get('size').split())
        points.extend((round(x+i*a,12), round(y+j*b,12)) for i in [-1,1] for j in [-1,1])
    footprints.append(hull(points))
assert footprints[0] == footprints[1]
cfg = {k:meta[k] for k in ('frame_id','width','height','origin','resolution','world','world_sha256','world_to_map')}
cfg.update(units='m', object_count=len(objects), objects=objects,
           robot=dict(frame_id='base_link', source='dog27 black / blackW trunk XY = base_link XY (simulation)',
                      models_sha256=models, vertices=footprints[0]))
print('# SDF world → map 恒等，父模型、link、collision 依次相乘。6 根圆桩 + 4 根立柱。')
print(yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, width=110))
