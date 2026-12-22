"""零位凸包的固定姿态静态诊断。用连续几何检测碰撞，不增加规划或控制。"""
import numpy as np
from scipy.ndimage import label
from verify_o08 import X, Y, XX, YY, X0, X1, Y0, Y1, FIELD, D


def collision_map(angle):
    theta = np.radians(angle)
    cs, sn = np.cos(theta), np.sin(theta)
    hull = np.array(FIELD["robot"]["vertices"]) @ np.array([[cs,sn],[-sn,cs]])
    hmin, hmax = hull.min(0), hull.max(0)
    # 对矩形 F0，足迹最外点只需检查凸包投影的四个极值。
    over = np.maximum.reduce([X0-XX-hmin[0], XX+hmax[0]-X1,
                              Y0-YY-hmin[1], YY+hmax[1]-Y1, np.zeros_like(XX)])
    obstacle = np.zeros(XX.shape, dtype="uint16")
    edges = np.roll(hull,-1,axis=0)-hull
    normal = np.c_[-edges[:,1],edges[:,0]]
    for n, obj in enumerate(FIELD["objects"]):
        circle = obj["type"]=="circle"
        if circle:
            center = np.asarray(obj["center"])
            width = np.full(2,obj["radius"])
        else:
            rect = np.asarray(obj["vertices"])
            center, width = rect.mean(0), np.ptp(rect,axis=0)/2
            assert np.allclose(abs(rect-center),width)
        # 先用包围框剪枝。dx、dy 是实体中心相对参考点的局部平移。
        ij = np.where((XX+hmax[0]>=center[0]-width[0]) & (XX+hmin[0]<=center[0]+width[0])
                      & (YY+hmax[1]>=center[1]-width[1]) & (YY+hmin[1]<=center[1]+width[1]))
        dx, dy = center[0]-XX[ij], center[1]-YY[ij]
        hit = np.ones(len(dx),bool)
        if circle:
            # 圆心在凸包内，或到任一线段最近点的距离不大于半径。
            near = np.zeros(len(dx),bool)
            for (px,py),(ux,uy) in zip(hull,edges):
                a,b=dx-px,dy-py
                hit &= ux*b-uy*a >= -1e-12
                t=np.clip((a*ux+b*uy)/(ux*ux+uy*uy),0,1)
                near |= (a-t*ux)**2+(b-t*uy)**2 <= obj["radius"]**2+1e-12
            hit |= near
        else:
            # 柱为轴对齐矩形，XY 轴已由包围框检查，再检查凸包全部边法线。
            for axis in normal:
                span = abs(axis)@width
                p = dx*axis[0]+dy*axis[1]
                h = hull@axis
                hit &= (p+span>=h.min()-1e-12)&(p-span<=h.max()+1e-12)
        obstacle[ij] |= hit.astype("uint16")<<n
    return over.round(9), obstacle


def through(mask):
    """四邻域洪泛，只保留同时触及入口和出口截面的连通分量。"""
    tags,_ = label(mask,structure=[[0,1,0],[1,1,1],[0,1,0]])
    ids = np.intersect1d(tags[0],tags[-1])
    return np.isin(tags,ids[ids>0])


def required(mask, exceed):
    """逐步限制越线量，求仍存在静态连通分量所需的最低上限。"""
    if not through(mask).any():
        return None
    values = np.unique(exceed[mask])
    lo,hi = 0,len(values)-1
    while lo<hi:
        mid=(lo+hi)//2
        if through(mask&(exceed<=values[mid])).any():
            hi=mid
        else:
            lo=mid+1
    return round(float(values[lo]),7)


def names(bits):
    return "|".join(o["id"] for i,o in enumerate(FIELD["objects"]) if bits&(1<<i)) or "-"


def diagnose(rows,key,mask,index,poses):
    ref = np.maximum(0,-D[index])
    for angle,(over,hit) in poses.items():
        hull,collision = over[index],hit[index]
        free = mask&(collision==0)
        needed = required(free,hull)
        rows.append(dict(**key,yaw_deg=angle,eligible=int(mask.sum()),
            collide=int((mask&~free).sum()),outside=int((mask&(hull>0)).sum()),
            max_reference_m=round(float(ref[mask].max(initial=0)),7),
            max_body_m=round(float(hull[mask].max(initial=0)),7),
            min_body_limit_m=needed,object_clear_link=int(needed is not None),
            F0_body_link=int(needed==0)))
