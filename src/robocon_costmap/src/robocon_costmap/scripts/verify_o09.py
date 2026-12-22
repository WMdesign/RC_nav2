"""独立复算边界，按实测原点对齐，检查发布层与真实坐标。"""
import sys,csv
from pathlib import Path
import numpy as np
from verify_o08 import (arrays,read,write,count,C,FIELD,F0,D,XX,YY,X,Y,X0,X1,Y0,Y1,Q,
    R,FINAL,SOFT,HARD,T,LAYERS,independent,provenance)

def records(path):
    with path.open() as f: return list(csv.DictReader(f))

def verify(root):
    old=C.parents[1]/'evidence/O08'
    z={g:arrays(root/g/'layers.npz') for g in 'BTD'}
    b,t,a=z.values()
    ref=arrays(old/'B/layers.npz')
    assert b.keys()==t.keys()==a.keys()==ref.keys()
    for k in b: np.testing.assert_array_equal(b[k],ref[k],err_msg=k)
    valid=provenance(root,b)
    geometry=[]; sides=[]; diag={}; aligned={}; points=[]; checks=[]
    for g,d,n in [('B',.2,0),('T',.25,0),('D',.25,26)]:
        params=read(root/g/'options.yaml')
        assert params.pop('boundary.outward_offset')==d and params.pop('output_crop_cells',0)==n
        baseline=read(old/'B/options.yaml')
        baseline.pop('boundary.outward_offset')
        assert params==baseline
        meta=records(root/('launch_'+g+'.csv'))[0]
        ox,oy,q=[float(meta[k]) for k in ('origin_x','origin_y','resolution')]
        w,h=int(meta['width']),int(meta['height'])
        x=ox+(np.arange(w)+.5)*q; y=oy+(np.arange(h)+.5)*q
        i=np.floor((x+7.75)/Q).astype(int); j=np.floor((y+3.60)/Q).astype(int)
        np.testing.assert_array_equal(i,np.arange(n,610-n))
        np.testing.assert_array_equal(j,np.arange(n,284-n))
        err=max(abs(X[i]-x).max(),abs(Y[j]-y).max())
        assert err<1e-12 and q==Q
        aligned[g]=ix=np.ix_(j,i)
        for k,v in z[g].items(): assert v.shape==(h,w),k
        if g!='D':
            fd,bh,eh,line=independent(z[g],d)
        else:
            fd,bh,eh,line=[v[ix] for v in (fd,bh,eh,line)]
        boundary=z[g]['boundary_mask'].astype(bool)
        np.testing.assert_array_equal(boundary,~fd)
        ground=valid[ix] & (z[g][T]!=255)
        known=(z[g][FINAL]<=252)&ground&fd
        assert not ((z[g][FINAL]<=252)&~known).any()
        assert np.all(z[g][FINAL][boundary]==254)
        assert np.all(z[g][HARD][eh]>0)
        diag[g]=dict(boundary_hard=bh,entity_hard=eh,known=known,Fd=fd,F0=F0[ix],valid=ground)
        np.savez_compressed(root/g/'diagnostic.npz',**diag[g])
        pads=[int(v) for v in (boundary[h//2].argmin(),boundary[h//2,::-1].argmin(),
              boundary[:,w//2].argmin(),boundary[::-1,w//2].argmin())]
        pad={'B':32,'T':30,'D':4}[g]
        assert pads==[pad]*4 and count(boundary)==w*h-(w-2*pad)*(h-2*pad)
        inside=fd&~F0[ix]
        geometry.append(dict(group=g,w=w,h=h,x=ox,y=oy,q=q,yaw=0,world_max_error=err,
            left=pads[0],right=pads[1],bottom=pads[2],top=pads[3],
            Fd_left=X0-d,Fd_right=X1+d,Fd_bottom=Y0-d,Fd_top=Y1+d,
            exterior=count(boundary),interior_254=count(fd&(z[g][FINAL]==254)),
            interior_254_nonentity=count(fd&(z[g][FINAL]==254)&(z[g]['obstacle_mask']==0)),
            terrain_unknown=count(z[g][T]==255),unknown=count(z[g][FINAL]==255),
            extension=count(inside),no_ground=count(inside&~ground),known_ext=count(inside&known),
            reference_max=round(max(0.,-D[ix][known].min()),6)))
        for k in range(-pad,15):
            r=k+pad
            for side,u,v in [('S',w//2,r),('N',w//2,h-1-r),('W',r,h//2),('E',w-1-r,h//2),
                ('SW',r,r),('SE',w-1-r,r),('NW',r,h-1-r),('NE',w-1-r,h-1-r)]:
                assert boundary[v,u]==(k<0) and bh[v,u]==(k<8)
                assert bool(z[g][SOFT][v,u])==(8<=k<12)
                sides.append(dict(group=g,side=side,k=k,x=x[u],y=y[v],boundary=int(boundary[v,u]),
                    edt=z[g]['boundary_distance'][v,u],line=z[g]['boundary_line_distance'][v,u],
                    **{key:int(z[g][key][v,u]) for key in LAYERS}))
        f=records(root/g/'frames.csv')
        assert [int(float(row['frame'])) for row in f]==list(range(-10,100))
        assert all(float(row['all_ms'])>0 for row in f)
    # 网格点在边上时按正方向归格，检查 F0、六桩及平台四角。
    markers=[('F0_'+str(k),*p) for k,p in enumerate(FIELD['boundary'])]
    markers.extend((o['id'],*o['center']) for o in FIELD['objects'] if o['type']=='circle')
    for obj in records(root/'collisions.csv'):
        if obj['id'].startswith('platform_'):
            markers.extend((obj['id']+'_'+u+'_'+v,float(obj[u]),float(obj[v])) for u in ['xmin','xmax'] for v in ['ymin','ymax'])
    for label,x,y in markers:
        bx,by=np.floor(np.round([(x+7.75)/Q,(y+3.6)/Q],9)).astype(int)
        dx,dy=np.floor(np.round([(x-ox)/Q,(y-oy)/Q],9)).astype(int)
        assert (bx-dx,by-dy)==(26,26)
        points.append(dict(name=label,x=x,y=y,B_i=bx,B_j=by,D_i=dx,D_j=dy))
    dynamic={FINAL,HARD,SOFT,'display','boundary_mask','boundary_line_distance','boundary_distance','hard_distance'}
    def compare(tag,k,m,v):
        different=~((m==v)|(np.isnan(m)&np.isnan(v)))
        f=np.isfinite(m)&np.isfinite(v)
        mx=abs(m[f].astype(float)-v[f]).max(initial=0)
        checks.append(dict(pair=tag,layer=k,cells=m.size,diff=count(different),max_abs=mx))
        if tag=='TD' or k not in dynamic: assert not different.any(),(tag,k)
    for k in b:
        compare('BT',k,b[k],t[k])
        compare('TD',k,t[k][ix],a[k])
    for k in ('entity_hard','known','boundary_hard','valid'):
        compare('TD',k,diag['T'][k][ix],diag['D'][k])
    compare('TD','unknown',t[FINAL][ix]==255,a[FINAL]==255)
    compare('BT','entity_hard',diag['B']['entity_hard'],diag['T']['entity_hard'])
    compare('BT','observation',diag['B']['valid'],diag['T']['valid'])
    delta=t[FINAL]-b[FINAL]
    retreat=diag['B']['boundary_hard']&~diag['T']['boundary_hard']
    released=(b[HARD]>0)&(t[HARD]==0)
    assert not (released&diag['T']['entity_hard']).any()
    stats=[]
    for name,m in [('canvas',np.ones_like(F0)),('F0',F0),('extension',diag['T']['Fd']&~F0)]:
        stats.append(dict(region=name,boundary_retreat=count(m&retreat),released=count(m&released),
            lower=count(m&(delta<0)),higher=count(m&(delta>0)),same=count(m&(delta==0)),
            changed=count(m&(delta!=0)),old_seed_left=count(m&(b['boundary_mask']==1)&(t['boundary_mask']==0))))
    for filename,rows in [('geometry',geometry),('sides',sides),('coordinates',points),('compare',checks),('delta',stats)]:
        write(root/(filename+'.csv'),rows)
    print('B = O08; BT independent EDT + fusion PASS; TD all retained layers PASS',geometry[-1],stats)

if __name__=='__main__': verify(Path(sys.argv[1]).resolve())
