"""复用 O07 的世界截线和连续段测宽，另作受限四邻域连通及姿态检查。"""
import sys
import csv
from pathlib import Path

import numpy as np

from verify_o08 import (C, X, Y, D, XX, YY, X1, Y0, Q, R, LEVELS, GROUPS, LAYERS, T,
                        FINAL, HARD, arrays, write, regions, longest)
from footprint_o08 import through, required, collision_map, names, diagnose


def windows():
    yield from regions()
    with (C/"config/o08_gates.csv").open() as f:
        for row in csv.DictReader(f):
            l,u,b,t,mark = [float(row[k]) for k in ("x0","x1","y0","y1","landmark")]
            yield row["id"],row["axis"],(l,u,b,t),mark


def box(axis,bounds,ext):
    l,u,b,t=bounds
    if axis=="y":
        b-=ext
    else:
        u+=ext
    cols=np.flatnonzero((X>=l)&(X<u))
    rows=np.flatnonzero((Y>=b)&(Y<t))
    # 结果第一维总是沿关卡行进，第二维为从外向内的横截线。
    if axis=="y":
        return X[cols],np.meshgrid(rows,cols,indexing="xy")
    return Y[rows],np.meshgrid(rows,cols[::-1],indexing="ij")


def targets(name,mark,fixed):
    result = [mark]
    extra = {"south_piles":[3.3,4.2,5.1,6.0,3.75,4.65,5.55],
             "east_piles":[-2.,-1.1,-.2,-1.55,-.65],"platforms":[-6.225],
             "posts":[1.42],"tires":[-2.7125,-2.9625,-2.9375]}
    return sorted(set(int(np.argmin(abs(fixed-x-1e-10))) for x in result+extra.get(name,[])))


def run(root):
    poses={a:collision_map(a) for a in [0,180,15,-15,90,-90,75,105]}
    expected={}
    for filename in ("o07_sections.csv","o08_gates.csv"):
        assert (C/"config"/filename).read_bytes()==(root/"freeze"/filename).read_bytes()
    # 对照归档的 O07 全部横截线，而非仅复核摘要中的代表格。
    with (C.parents[1]/"evidence/O07/widths.csv").open() as f:
        for row in csv.DictReader(f):
            if row["group"]=="C":
                expected[row["region"],float(row["position_m"])]=[
                    round(float(row[k])/Q) for k in ("gap_m","le25_m","le50_m","le100_m")]
    links,feet,profiles,widths,marks,samples=[],[],[],[],[],[]
    last,first={},{}
    for g,d in GROUPS.items():
        z=arrays(root/g/"layers.npz")
        diag=arrays(root/g/"diagnostic.npz")
        for name,axis,bounds,mark in windows():
            angles=[0,180,15,-15] if axis=="y" else [90,-90,75,105]
            for scope,extension in [("F0",0.),("Fd",d)]:
                fixed,ij=box(axis,bounds,extension)
                ix=tuple(ij)
                hard=z[HARD][ix]>0
                # 跳过本侧 EDT 硬带，禁止从柱体另一侧借道。遇未知不跨格连通。
                start=max(0,round(np.floor(R/Q))-round((d-extension)/Q))
                corridor=np.zeros_like(hard)
                corridor[:,start:]=np.logical_and.accumulate(~hard[:,start:],axis=1)
                known=diag["known"][ix]&corridor
                cost=z[FINAL][ix]
                key=dict(group=g,scope=scope,region=name)
                hints=targets(name,mark,fixed)
                w=[]
                critical=set()
                for level,limit in LEVELS.items():
                    ok=known&(cost<=limit)
                    sizes=np.array([longest(line) for line in ok])
                    w.append(sizes)
                    k=int(sizes.argmin())
                    critical.add(k)
                    link=through(ok)
                    needed=required(ok,np.maximum(0,-D[ix]))
                    track=(scope,name,level)
                    if link.any():
                        first.setdefault(track,d)
                    if track in last:
                        prev,connected=last[track]
                        assert np.all(sizes>=prev) and not (connected and not link.any()),track
                    last[track]=(sizes,link.any())
                    info=dict(**key,level=level)
                    links.append(dict(**info,entry=fixed[0],exit=fixed[-1],min_cells=sizes[k],
                        min_m=round(sizes[k]*Q,4),first_min=fixed[k],connected=int(link.any()),
                        connected_cells=int(link.sum()),known_at_level=int(ok.sum()),
                        min_reference_limit_m=needed))
                    diagnose(feet,info,ok,ix,{a:poses[a] for a in angles})
                w=np.array(w).T
                for j,pos in enumerate(fixed):
                    vals=dict(**key,axis=axis,pos=pos,
                              **{lev+"_m":round(n*Q,4) for lev,n in zip(LEVELS,w[j])})
                    widths.append(vals)
                    if j in hints:
                        marks.append(vals)
                    if g=="O07" and scope=="F0" and (name,pos) in expected:
                        assert w[j].tolist()==expected.pop((name,pos)),vals
                # 任意相邻线没有共同可通格，就不存在四邻域横穿；对首个断点补录两侧剖面。
                for limit in LEVELS.values():
                    ok=known&(cost<=limit)
                    breaks=np.flatnonzero(~(ok[:-1]&ok[1:]).any(axis=1))
                    if breaks.size:
                        critical.update([breaks[0],breaks[0]+1])
                for j in sorted(set(hints)|critical):
                    allowed=np.flatnonzero(known[j])
                    # 不通时也保留沿外沿的代表格，且导出整个截面，不能只取局部最小值。
                    pick=int(allowed[cost[j,allowed].argmin()]) if allowed.size else start
                    for i in range(len(cost[j])):
                        v,u=ij[0][j,i],ij[1][j,i]
                        sample=dict(**key,axis=axis,pos=fixed[j],x=X[u],y=Y[v],
                            depth_m=round(Y[v]-Y0 if axis=="y" else X1-X[u],5),
                            reference_over_m=round(max(0,-D[v,u]),5),
                            target=int(corridor[j,i]),known=int(known[j,i]),
                            boundary_hard=int(diag["boundary_hard"][v,u]),
                            entity_hard=int(diag["entity_hard"][v,u]),
                            valid_mask=int(z["valid_mask"][v,u]),elevation=float(z["elevation"][v,u]),
                            db=round(float(z["boundary_distance"][v,u]),6),
                            de=round(float(z["obstacle_distance"][v,u]),6),
                            **{k:int(z[k][v,u]) for k in LAYERS})
                        for a in (0,180,90,-90):
                            over,hit=poses[a]
                            sample["body_"+str(a)+"_deg_m"]=round(over[v,u],7)
                            sample["hit_"+str(a)+"_deg"]=names(hit[v,u])
                        profiles.append(sample)
                        if i==pick:
                            samples.append(sample)
        print(g,"corridors OK",flush=True)
    assert not expected
    for row in links:
        row["first_pass_m"]=first.get((row["scope"],row["region"],row["level"]),"none")
    for filename,rows in [("links",links),("footprint",feet),("widths",widths),
                          ("landmarks",marks),("profiles",profiles),("samples",samples)]:
        write(root/(filename+".csv"),rows)
        for g in GROUPS:
            write(root/g/(filename+".csv"),[r for r in rows if r["group"]==g])
    print(len(widths),"widths",len(links),"links",len(feet),"poses; O07 all archived widths identical")


if __name__=="__main__":
    run(Path(sys.argv[1]))
