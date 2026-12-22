"""R07-O08 原始层独立核验。地图专用断言有意锁定 O07 的世界坐标与参数。"""
import csv
import hashlib
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt as edt

from generate import prepare
from verify_o07 import (C, S, read, Q, R, X0, X1, Y0, Y1, T, TS, OB, SOFT, HARD, FINAL,
                        longest, regions)

GROUPS = dict(O07=0., A=.10, B=.20, C=.30)
X = np.round(-7.75 + (np.arange(610)+.5)*Q, 6)
Y = np.round(-3.60 + (np.arange(284)+.5)*Q, 6)
XX, YY = np.meshgrid(X, Y)
D = np.minimum.reduce([XX-X0, X1-XX, YY-Y0, Y1-YY])
F0 = D > 0
FIELD = read(C/"maps/optimized_o07/field.yaml")
LAYERS = [T, TS, OB, SOFT, HARD, FINAL]
LEVELS = {"known":252, "le25":25, "le50":50, "le100":100}


def write(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        w = csv.DictWriter(stream, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def count(mask):
    return int(np.count_nonzero(mask))


def arrays(file):
    with np.load(file) as z:
        return dict(z)


def provenance(root, frozen):
    # 只在临时目录复采原始 570×244，绝不把新地面写回输入。
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        _, records = prepare(folder, read(C/"config/optimized.yaml"))
        field = read(folder/"field.yaml")
        for k in ("world_sha256", "boundary", "robot", "objects", "world_to_map"):
            assert FIELD[k] == field[k], k
        assert field["origin"] == [-7.25, -3.1] and field["resolution"] == Q
        assert FIELD["origin"] == [-7.75, -3.6] and FIELD["resolution"] == Q
        assert FIELD["width"] == 610 and FIELD["height"] == 284
        assert FIELD["boundary"] == [[X0,Y0],[X1,Y0],[X1,Y1],[X0,Y1]]
        for k in read(folder/"elevation.yaml")["layers"]:
            v = np.loadtxt(folder/(k+".csv"), dtype=np.float32, delimiter=",")
            np.testing.assert_array_equal(v, frozen[k][20:-20,20:-20], err_msg=k)
        (root/"collisions.csv").write_bytes((folder/"collisions.csv").read_bytes())
        print("Ground plane +",len(records),"collisions; resampled 5 layers = O07 input, 0 errors")
    valid = (frozen["valid_mask"] == 1) & np.isfinite(frozen["elevation"])
    np.testing.assert_array_equal(valid, np.isfinite(frozen["surface_elevation"]))
    assert not valid[:20].any() and valid.sum() == 570*244
    files = [*(C/"maps/optimized_o07").glob("*"), *(C/"config").glob("*.yaml"),
             *(C/"config").glob("*.csv"), S/"worlds/ROBOCON2027.world",
             S/"models/ground_plane/model.sdf", S/"config/reference.yaml",
             S/"robots/reference_robot/robot.urdf", *(S/"worlds/meshes").glob("*")]
    (root/"inputs.sha256").write_text("".join(
        hashlib.sha256(p.read_bytes()).hexdigest()+"  "+str(p.relative_to(C.parents[1]))+"\n"
        for p in sorted(files)))
    return valid


def independent(z, d):
    # 直接用四个半空间和 SciPy EDT 复核，独立于 C++ 叉积与一维下包络。
    line = np.maximum(0, D+d)
    fd = line > 0
    db = edt(fd)*Q
    de = edt(z["obstacle_mask"] == 0)*Q
    bh = db <= np.nextafter(R, np.inf)
    eh = de <= np.nextafter(R, np.inf)
    hard = np.select([(~fd)|(de == 0), bh|eh], [254,253], 0)
    soft = np.where((~bh)&(line<.30),
                    np.floor(100*np.exp(-15*np.maximum(0,line-R))+.5),0)
    es = np.where(de<=np.nextafter(.45,np.inf),
                  np.floor(252*np.exp(-6*np.maximum(0,de-R))),0)
    final = np.where(hard,hard,np.where(z[T]==255,255,np.maximum.reduce([z[T],z[TS],es,soft])))
    display = np.select([final==255,final==254,final==253],[-1,100,99],(98*final+126)//252)
    for k, v in [("boundary_mask",~fd), ("boundary_distance",db), ("boundary_line_distance",line),
                 ("obstacle_distance",de), ("hard_distance",np.minimum(db,de)), (OB,es),
                 (SOFT,soft), (HARD,hard), (FINAL,final), ("display",display)]:
        np.testing.assert_array_equal(z[k], v.astype(z[k].dtype), err_msg=k)
    assert np.all(final[~fd] == 254)
    assert np.all(final[(z[T]==255)&(hard==0)] == 255)
    np.testing.assert_allclose((db-line)[fd],Q/2,atol=1e-12,rtol=0)
    return fd, bh, eh, line


def verify(root):
    frozen = arrays(root/"freeze/C/layers.npz")
    valid = provenance(root, frozen)
    dynamic = {FINAL,HARD,SOFT,"display","boundary_mask","boundary_line_distance",
               "boundary_distance","hard_distance"}
    stats, timing, sides, geometry = [], [], [], []
    previous, old_bh = frozen[FINAL], frozen["boundary_distance"] <= R
    for group, d in GROUPS.items():
        folder = root/group
        z = arrays(folder/"layers.npz")
        assert read(folder/"field.yaml") == FIELD
        params = read(folder/"options.yaml")
        assert params.pop("boundary.outward_offset") == d
        assert params == {**read(C/"config/optimized.yaml")["inflation"],
                          **read(C/"config/optimized_o07.yaml")["inflation"]}
        assert "offset=%.9f hard=EDT"%d in (folder/"node.log").read_text()
        assert z.keys() == frozen.keys()
        for k in frozen:
            if not d or k not in dynamic:
                np.testing.assert_array_equal(z[k],frozen[k],err_msg=k)
        fd, bh, eh, line = independent(z,d)
        band = fd & ~F0
        evidence = valid & (z[T]!=255)
        known = (z[FINAL]<=252) & evidence & fd
        assert not np.any(~evidence & (z[FINAL]<=252))
        assert not np.any(eh & (z[HARD]==0))
        assert not np.any(bh & ~old_bh & F0)
        assert np.all(z[FINAL][F0] <= previous[F0])
        previous, old_bh = z[FINAL], bh
        released = (frozen[HARD]>0) & (z[HARD]==0)
        diff = z[FINAL].astype("i2")-frozen[FINAL].astype("i2")
        np.savez_compressed(folder/"diagnostic.npz", F0=F0, Fd=fd, added=band,
            boundary_hard=bh, entity_hard=eh, overlap=eh&bh, valid_ground=valid, known=known,
            delta_final=diff, delta_boundary_soft=z[SOFT]-frozen[SOFT], released=released)
        row = dict(group=group,d_m=d,margin_m=round(1-d,3),f0_cells=count(F0),
            f0_boundary_hard=count(bh&F0),f0_entity_hard=count(eh&F0),f0_overlap=count(eh&bh&F0),
            fd_overlap=count(eh&bh&fd),canvas_overlap=count(eh&bh),
            f0_hard=count(F0&(z[HARD]>0)),f0_boundary_retreat=count(F0&(frozen["boundary_distance"]<=R)&~bh),
            f0_released=count(F0&released), f0_lower=count(F0&(diff<0)),
            f0_higher=count(F0&(diff>0)),f0_equal=count(F0&(diff==0)),
            f0_unknown=count(F0&(z[FINAL]==255)),entity_released=count(eh&released),
            outside_pass=count(~fd&(z[FINAL]<=252)),band_cells=count(band),
            band_m2=round(count(band)*Q**2,6),band_valid=count(band&valid),
            band_missing=count(band&~valid),band_T_unknown=count(band&(z[T]==255)),
            band_T_nonzero=count(band&(z[T]>0)&(z[T]<253)),band_unblocked=count(band&released),
            band_known=count(band&known),band_253=count(band&(z[HARD]==253)),
            fd_half_extra=count(fd&~bh&(line<=R)), fd_half_net=count(fd&~bh&(line<=R)&~eh),
            f0_half_extra=count(F0&~bh&(line<=R)))
        stats.append(row)
        print(group, "full-grid independent + invariant checks PASS", row)
        write(folder/"summary.csv",[row])
        rect = [round(v,6) for v in (X0-d,X1+d,Y0-d,Y1+d)]
        # 将计算节点实际打印的 Fd 顶点逐一和期望矩形比对。
        for i,(u,v) in enumerate([(0,2),(1,2),(1,3),(0,3)]):
            expected="vertex %d F0=(%.6f,%.6f) Fd=(%.6f,%.6f)"%(
                i,*FIELD["boundary"][i],rect[u],rect[v])
            assert expected in (folder/"node.log").read_text()
        geometry.append(dict(group=group,frame="map",yaw=0,q=Q,w=610,h=284,ox=-7.75,oy=-3.6,
            xmax=7.5,ymax=3.5,F0_left=X0,F0_right=X1,F0_bottom=Y0,F0_top=Y1,
            Fd_left=rect[0],Fd_right=rect[1],Fd_bottom=rect[2],Fd_top=rect[3]))
        # 四边及对角方向始终从 Fd 外一格读起，覆盖两端临界格。
        pad = 40-round(d/Q)
        for k in range(-1,18):
            i=pad+k
            for side, u,v in [("S",402,i),("N",402,283-i),("W",i,144),("E",609-i,144),
                    ("SW",i,i),("SE",609-i,i),("NW",i,283-i),("NE",609-i,283-i)]:
                assert bh[v,u] == (k<8)
                assert bool(z[SOFT][v,u]) == (8<=k<12)
                sides.append(dict(group=group,side=side,index=k,x=X[u],y=Y[v],
                   F0_depth=round(D[v,u],6),Fd_depth=round(D[v,u]+d,6),edt=round(float(z["boundary_distance"][v,u]),6),
                   boundary_hard=int(bh[v,u]),entity_hard=int(eh[v,u]),
                   **{key:int(z[key][v,u]) for key in LAYERS}))
        f=np.genfromtxt(folder/"frames.csv",delimiter=",",names=True)
        np.testing.assert_array_equal(f["frame"],np.arange(-10,100))
        for name in ("core_ms","all_ms"):
            ms=f[name][10:]
            assert np.isfinite(ms).all() and ms.min()>0
            timing.append(dict(group=group,metric=name,debug=True,warm=10,n=len(ms),
                mean=round(ms.mean(),4),p50=round(np.percentile(ms,50),4),p95=round(np.percentile(ms,95),4)))
    for name, rows in (("summary",stats),("sides",sides),("geometry",geometry),("timing",timing)):
        write(root/(name+".csv"),rows)


if __name__ == "__main__":
    verify(Path(sys.argv[1]))
