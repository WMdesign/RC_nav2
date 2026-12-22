"""复用 O08 固定窗、截线选择、四邻域和凸包碰撞。D 只读保留区。"""
from gates_o08 import (windows,box,targets,through,required,collision_map,names,diagnose,
    C, X,Y,D,X1,Y0,Q,R,LEVELS,LAYERS,T,FINAL,HARD,arrays,write,longest)
from verify_o09 import records
import numpy as np
from pathlib import Path
import sys

def run(root):
    old=C.parents[1]/'evidence/O08'
    for file in ['o07_sections.csv','o08_gates.csv']:
        assert (C/'config'/file).read_bytes()==(old/'freeze'/file).read_bytes()
    poses={a:collision_map(a) for a in [0,180,15,-15,90,-90,75,105]}
    links,feet,widths,marks,profiles,risk=[],[],[],[],[],[]
    for g,d,n in [('B',.2,0),('D',.25,26)]:
        z=arrays(root/g/'layers.npz')
        diag=arrays(root/g/'diagnostic.npz')
        # 全图按八个离散航向，另列剔除六桩四柱相交姿态后的极值。
        sl=np.s_[n:284-n,n:610-n]
        for ang,(over,hit) in poses.items():
            for scope,mask in [('F0',diag['F0']),('Fd',diag['Fd'])]:
                eligible=diag['known']&mask
                for clear in [False,True]:
                    pick=eligible & ((hit[sl]==0) if clear else True)
                    j,i=np.unravel_index(np.where(pick,over[sl],-1).argmax(),pick.shape)
                    risk.append(dict(group=g,scope=scope,yaw=ang,entity_clear=int(clear),eligible=int(pick.sum()),
                        reference_max=round(max(0.,-D[sl][pick].min()),6),
                        hull_max=over[sl][j,i],x=X[i+n],y=Y[j+n]))
        for name,axis,bounds,mark in windows():
            angles=[0,180,15,-15] if axis=='y' else [90,-90,75,105]
            for scope,extension in [('F0',0.),('Fd',d)]:
                fixed,ij=box(axis,bounds,extension)
                ix=tuple(ij)
                local=tuple(v-n for v in ij)
                for v,size in zip(local,z[FINAL].shape): assert v.min()>=0 and v.max()<size
                hard=z[HARD][local]>0
                start=max(0,round(np.floor(R/Q))-round((d-extension)/Q))
                corridor=np.zeros_like(hard)
                corridor[:,start:]=np.logical_and.accumulate(~hard[:,start:],axis=1)
                known=diag['known'][local]&corridor
                cost=z[FINAL][local]
                key=dict(group=g,scope=scope,region=name)
                hints=targets(name,mark,fixed)
                critical=set(hints)
                w=[]
                for level,limit in LEVELS.items():
                    ok=known&(cost<=limit)
                    sizes=np.array([longest(line) for line in ok])
                    w.append(sizes)
                    k=int(sizes.argmin())
                    critical.add(k)
                    link=through(ok)
                    needed=required(ok,np.maximum(0,-D[ix]))
                    info=dict(**key,level=level)
                    # 每个关键截面另存合格格心的 XY 列表，空列表说明无合格格。
                    def coords(j):
                        return '|'.join('%.4f,%.4f'%(X[ij[1][j,i]],Y[ij[0][j,i]]) for i in np.flatnonzero(ok[j]))
                    links.append(dict(**info,entry=fixed[0],exit=fixed[-1],min_cells=sizes[k],
                        min_m=round(sizes[k]*Q,4),first_min=fixed[k],connected=int(link.any()),
                        connected_cells=int(link.sum()),known_at_level=int(ok.sum()),
                        min_reference_limit_m=needed,entry_xy=coords(0),exit_xy=coords(-1),
                        min_xy=coords(k),min_positions='|'.join(map(str,fixed[sizes==sizes[k]]))))
                    diagnose(feet,info,ok,ix,{a:poses[a] for a in angles})
                    breaks=np.flatnonzero(~(ok[:-1]&ok[1:]).any(axis=1))
                    if breaks.size: critical.update([breaks[0],breaks[0]+1])
                w=np.array(w).T
                for j,pos in enumerate(fixed):
                    vals=dict(**key,axis=axis,pos=pos,**{lev+'_m':round(k*Q,4) for lev,k in zip(LEVELS,w[j])})
                    widths.append(vals)
                    if j in hints: marks.append(vals)
                for j in sorted(critical):
                    for i in range(len(cost[j])):
                        v,u=ij[0][j,i],ij[1][j,i]
                        p=(v-n,u-n)
                        sample=dict(**key,axis=axis,pos=fixed[j],x=X[u],y=Y[v],
                            reference_over_m=round(max(0,-D[v,u]),5),target=int(corridor[j,i]),
                            known=int(known[j,i]),boundary_hard=int(diag['boundary_hard'][p]),
                            entity_hard=int(diag['entity_hard'][p]),valid=int(diag['valid'][p]),
                            db=z['boundary_distance'][p],de=z['obstacle_distance'][p],
                            **{k:int(z[k][p]) for k in LAYERS})
                        for a in poses:
                            over,hit=poses[a]
                            sample['body_'+str(a)]=over[v,u]
                            sample['hit_'+str(a)]=names(hit[v,u])
                        profiles.append(sample)
    write(root/"risk.csv",risk)
    for name,rows in [('links',links),('footprint',feet),('widths',widths),('landmarks',marks),('profiles',profiles)]:
        write(root/(name+'.csv'),rows)
        if name!='profiles':
            prev=records(old/'B'/(name+'.csv'))
            new=[r for r in records(root/(name+'.csv')) if r['group']=='B']
            assert len(new)==len(prev)
            for a,b in zip(prev,new):
                assert all(a[k]==b[k] for k in a if k!='first_pass_m'),(a,b)
    print('O08 B all sections, connectivity and footprints match.',len(widths),'sections',len(links),'links',len(feet),'static poses')

if __name__=='__main__': run(Path(sys.argv[1]).resolve())
