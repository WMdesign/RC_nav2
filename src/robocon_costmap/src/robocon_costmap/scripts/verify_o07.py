"""用世界坐标对齐原始层，独立复算边界、融合、截面和时序。"""
import csv
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from sample_field import C, S, read

Q = .025
X0, X1, Y0, Y1 = -6.75, 6.50, -2.60, 2.50
x = X0 + (np.arange(530)+.5)*Q
y = Y0 + (np.arange(204)+.5)*Q
X, Y = np.meshgrid(x, y)
D = np.minimum.reduce([X-X0, X1-X, Y-Y0, Y1-Y])
R = read(S/"config/reference.yaml")["reference_geometry"]["inscribed_radius"]
FINAL = "global_costmap"
SOFT = "boundary_soft_inflation"
HARD = "hard_inflation"
OB = "obstacle_soft_inflation"
TS = "terrain_soft_inflation"
T = "terrain_cost"


def csvout(path, rows):
    with path.open("w") as f:
        writer = csv.writer(f)
        writer.writerows(rows)


def aligned(root, group):
    field = read(root/group/"field.yaml")
    ox, oy = field["origin"]
    ix = np.floor((x-ox)/Q).astype(int)
    iy = np.floor((y-oy)/Q).astype(int)
    np.testing.assert_allclose(ox+(ix+.5)*Q, x, atol=1e-12, rtol=0)
    np.testing.assert_allclose(oy+(iy+.5)*Q, y, atol=1e-12, rtol=0)
    with np.load(root/group/"layers.npz") as data:
        return {k:data[k][np.ix_(iy,ix)] for k in data.files}


def other(z):
    return np.maximum.reduce([z[T],z[TS],z[OB]])


def fuse(z, boundary):
    return np.where(z[HARD]>0,z[HARD],np.where(z[T]==255,255,np.maximum(other(z),boundary)))


def check(root):
    fa = read(root/"A/field.yaml")
    coord = [["group","feature","x","y","col","row","center_x","center_y"]]
    items = [("corner",p) for p in fa["boundary"]]
    items += [(o["id"],o["center"]) for o in fa["objects"] if "center" in o]
    items += [("platform",[-5.8,-2.4]),("wall",[1.96,1.6]),("tire",[-3.12,-2.56])]
    for group in "ABC":
        field = read(root/group/"field.yaml")
        assert all(field[k]==fa[k] for k in fa if k not in ("width","height","origin"))
        assert field["boundary"]==[[X0,Y0],[X1,Y0],[X1,Y1],[X0,Y1]]
        assert field["frame_id"]=="map" and field["world_to_map"]=="identity"
        offset = 20 if group=="A" else 40
        origin = np.array(field["origin"])
        size = np.array([field["width"],field["height"]])
        assert field["resolution"]==Q and np.all(size==[530+2*offset,204+2*offset])
        np.testing.assert_allclose(origin,[X0-offset*Q,Y0-offset*Q],rtol=0,atol=1e-12)
        for label,point in items:
            # 正好在格线上时选正向一格，记录格心量化误差，不能把线当格心。
            uv = (point-origin)/Q
            ij = np.floor(uv+1e-10).astype(int)
            center = origin+(ij+.5)*Q
            assert np.all(abs(center-point)<=Q/2+1e-12)
            assert np.all(np.floor((center-origin)/Q)==ij)
            assert np.all(ij-offset==np.floor((np.array(point)-[X0,Y0])/Q+1e-10))
            coord.append([group,label,*point,*ij,*center.round(6)])
        with np.load(root/group/"layers.npz") as a:
            outside = a["boundary_mask"]==1
            assert outside.shape==tuple(size[::-1]) and (~outside).sum()==X.size
            assert np.all(a[FINAL][outside]==254) and not a["obstacle_mask"][outside].any()
            hdist = np.minimum(distance_transform_edt(~outside),distance_transform_edt(a["obstacle_mask"]==0))*Q
            np.testing.assert_array_equal(a[HARD],np.where(hdist==0,254,np.where(hdist<=R,253,0)))
            if group!="A":
                new = np.ones_like(outside)
                new[20:-20,20:-20]=False
                with np.load(root/"A/layers.npz") as ref:
                    for key in ["elevation","valid_mask","low_clearance","ceiling_height","clearance"]:
                        np.testing.assert_array_equal(a[key][~new],ref[key].ravel())
                assert np.isnan(a["elevation"][new]).all() and not a["valid_mask"][new].any()
                assert np.all(a[T][new]==255) and np.all(a[FINAL][new]==254)
            if group=="C":
                assert not a[SOFT][outside].any()
            v = a[FINAL].astype(int)
            np.testing.assert_array_equal(a["display"],np.select(
                [v==255,v==254,v==253],[-1,100,99],default=(98*v+126)//252))
            print(group,"outside",outside.sum(),"passable",np.sum(v[outside]!=254),
                  "inside unknown",np.sum(v[~outside]==255),"outside terrain sources",
                  ((a[T]>0)&(a[T]<253)&outside).sum())
    csvout(root/"coordinates.csv",coord)
    a,b,c = [aligned(root,g) for g in "ABC"]
    for k in a:
        np.testing.assert_array_equal(a[k],b[k],err_msg="A/B "+k)
        if k not in [FINAL,SOFT,"display"]:
            np.testing.assert_array_equal(b[k],c[k],err_msg="B/C "+k)
    np.testing.assert_array_equal(other(b),other(c))
    np.testing.assert_array_equal(b[FINAL]==255,c[FINAL]==255)
    print("A/B all field layers identical",len(a),"B/C invariant",len(a)-3)
    db = (np.floor(D/Q)+1)*Q
    np.testing.assert_allclose(c["boundary_distance"],db,atol=2e-7)
    np.testing.assert_allclose(c["boundary_line_distance"],D,atol=2e-7)
    old = np.where(db<=.45,np.floor(252*np.exp(-6*np.maximum(0,db-R))),0)
    new = np.where((db>R)&(D<.30),np.floor(100*np.exp(-15*np.maximum(0,D-R))+.5),0)
    for z,layer in [(a,old),(b,old),(c,new)]:
        np.testing.assert_array_equal(layer,z[SOFT])
        np.testing.assert_array_equal(fuse(z,layer),z[FINAL])
    np.testing.assert_array_equal(fuse(b,new),c[FINAL])
    print("independent reconstruction errors 0. r",R,"hard253",np.sum(c[HARD]==253),
          "inside254",np.sum(c[HARD]==254),"EDT vs line boundary hard",
          np.sum(db<=R),np.sum(D<=R),"extra if geometry",np.sum((D<=R)&(c[HARD]==0)))
    for o in fa["objects"]:
        p = np.array(o["center"]) if "center" in o else np.mean(o["vertices"],axis=0)
        dist = np.hypot(X-p[0],Y-p[1])
        hit = (dist<.10)&(c["obstacle_mask"]==1)
        halo = (dist<.4)&(c[HARD]==0)&(c[OB]>0)
        assert hit.any() and np.all(c[OB][hit]==252) and halo.any()
        print(o["id"],"hits",hit.sum(),"soft outside hard",halo.sum())
    wall = (abs(X-2)<.04)&(Y>1.60)&(Y<2.40)
    assert not c[HARD][wall&(db>R)].any()
    print("wall",wall.sum(),"boundary-only hard",np.sum(wall&(db<=R)))
    rises = [["layer","x","y","B","C","delta"]]
    for k in [SOFT,FINAL]:
        delta=c[k]-b[k]
        print(k,"down/up/same",np.sum(delta<0),np.sum(delta>0),np.sum(delta==0),
              "min/max",delta.min(),delta.max())
        for j,i in zip(*np.where(delta>0)):
            rises.append([k,x[i],y[j],b[k][j,i],c[k][j,i],delta[j,i]])
    csvout(root/"rises.csv",rises)
    assert len(rises)==1
    same=(new<old)&(c[FINAL]==b[FINAL])
    free=c[HARD]==0
    print("unchanged despite cheaper boundary",same.sum(),"hard",np.sum(same&~free),
          "obstacle (including ties)",np.sum(same&free&(c[OB]>=c[TS])),
          "terrain",np.sum(same&free&(c[OB]<c[TS])))
    samples=[["x","y","hard","terrain","terrain_soft","obstacle_soft","B_boundary",
              "C_boundary","B_final","C_final"]]
    for u,v in [(3.7625,-2.2875),(4.2125,-2.2875),(6.2625,-1.9875),(-6.2125,-2.3875),
                (-5.5875,-2.2875),(-2.7875,-2.2875),(1.4125,-2.3875),(2.3125,-2.3875)]:
        i,j=np.argmin(abs(x-u)),np.argmin(abs(y-v))
        samples.append([u,v,*[int(z[k][j,i]) for z,k in [(c,HARD),(c,T),(c,TS),(c,OB),
                                                        (b,SOFT),(c,SOFT),(b,FINAL),(c,FINAL)]]])
    csvout(root/"samples.csv",samples)
    return a,b,c


def regions():
    with (C/"config/o07_sections.csv").open() as f:
        for row in csv.DictReader(f):
            l,u,b,t,mark=[float(row[k]) for k in ("x0","x1","y0","y1","landmark")]
            yield row["id"],row["axis"],(l,u,b,t),mark


def longest(mask):
    # 一个横截面只计最长连续段。超阈值、硬区或未知格都会截断。
    k=np.flatnonzero(np.diff(np.r_[False,mask,False]))
    if len(k)==0:
        return 0
    return max(k[1::2]-k[::2])


def sections(root, groups):
    levels=["known","le25","le50","le100"]
    area=[["region","group",*levels,*[k+"_m2" for k in levels]]]
    lines=[["region","axis","position_m","group","gap_m","le25_m","le50_m","le100_m",
            "gap_change_m","change25_m","change50_m","change100_m"]]
    profiles=[["region","group","x","y","d_line","d_edt","hard","terrain","terrain_soft",
               "object_soft","boundary_soft","final"]]
    for name,axis,(l,u,b,t),mark in regions():
        cols=np.flatnonzero((x>=l)&(x<u))
        rows=np.flatnonzero((y>=b)&(y<t))
        fixed=x[cols] if axis=="y" else y[rows]
        target=np.argmin(abs(fixed-mark-1e-10))
        for g,z in zip("ABC",groups):
            valid=(z[HARD]==0)&(z[FINAL]!=255)
            masks=[valid]+[valid&(z[FINAL]<=k) for k in (25,50,100)]
            counts=[m[np.ix_(rows,cols)].sum() for m in masks]
            area.append([name,g,*counts,*np.round(np.array(counts)*Q**2,7)])
            widths=[]
            for j,pos in enumerate(fixed):
                # 从场地线向场内量，跨过边界固有的 8 格硬带后，遇首个硬格即止。
                idx=(rows,cols[j]) if axis=="y" else (rows[j],cols[::-1])
                start=int(np.floor(R/Q))
                stop=np.flatnonzero(z[HARD][idx][start:]>0)
                end=start+stop[0] if len(stop) else len(z[HARD][idx])
                widths.append([longest(m[idx][start:end]) for m in masks])
                if j==target:
                    profiles.extend([[name,g,*v] for v in zip(X[idx].round(5),Y[idx].round(5),
                        D[idx].round(5),*[z[k][idx] for k in
                        ["boundary_distance",HARD,T,TS,OB,SOFT,FINAL]])])
            w=np.array(widths)
            if g=="A":
                original=w
            for pos,vals,delta in zip(fixed,w,w-original):
                lines.append([name,axis,round(pos,5),g,*(vals*Q).round(5),*(delta*Q).round(5)])
            if g!="B":
                j=w[:,0].argmin()
                print(name,g,counts,"min gap at",round(fixed[j],5),w[j],"mark",
                      round(fixed[target],5),w[target],"min each",w.min(0))
    for file,rows in [("area",area),("widths",lines),("profiles",profiles)]:
        csvout(root/(file+".csv"),rows)


def timing(root):
    rows=[["group","metric","n","mean_ms","p50_ms","p95_ms","mean_vs_A_pct","p50_vs_A_pct","p95_vs_A_pct"]]
    ref={}
    for g in "ABC":
        f=np.genfromtxt(root/g/"frames.csv",delimiter=",",names=True)
        np.testing.assert_array_equal(f["frame"],np.arange(-10,100))
        for k in ["core_ms","all_ms"]:
            v=f[k][f["frame"]>=0]
            vals=np.array([np.mean(v),*np.percentile(v,[50,95])])
            if g=="A":
                ref[k]=vals
            rows.append([g,k,len(v),*vals.round(4),*((vals/ref[k]-1)*100).round(3)])
    csvout(root/"timing.csv",rows)


if __name__=="__main__":
    root=Path(sys.argv[1])
    sections(root,check(root))
    timing(root)
