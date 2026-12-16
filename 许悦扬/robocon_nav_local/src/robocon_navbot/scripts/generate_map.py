#!/usr/bin/env python3
"""Generate geometric walkability maps from collision mesh (stdlib only).
Not SLAM maps. Unknown regions retain the full map's drop/obstacle mask.
"""
import json
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

RES, MIN, N = 0.05, -5.6, 224
FREE, OCC, UNKNOWN = 254, 0, 205


def generate(package, output):
    mesh_dir=package/'models/robocon2027_field/meshes'
    triangles=[]
    for name in ('field_collision.stl','l2_training_ramps.stl'):
        data=(mesh_dir/name).read_bytes()
        count=struct.unpack_from('<I',data,80)[0]
        assert len(data)==84+count*50
        triangles.extend(struct.iter_unpack('<12fH',data[84:]))
    heights=[-math.inf]*(N*N)
    slopes=[math.inf]*(N*N)
    for v in triangles:
        a,b,c=v[3:6],v[6:9],v[9:12]
        ux,uy,uz=(b[k]-a[k] for k in range(3))
        vx,vy,vz=(c[k]-a[k] for k in range(3))
        nx,ny,nz=uy*vz-uz*vy,uz*vx-ux*vz,ux*vy-uy*vx
        if abs(nz)<1e-10: continue
        slope=math.hypot(nx,ny)/abs(nz)
        x0=max(0,math.floor((min(a[0],b[0],c[0])-MIN)/RES))
        x1=min(N-1,math.floor((max(a[0],b[0],c[0])-MIN)/RES))
        y0=max(0,math.floor((min(a[1],b[1],c[1])-MIN)/RES))
        y1=min(N-1,math.floor((max(a[1],b[1],c[1])-MIN)/RES))
        for row in range(y0,y1+1):
            y=MIN+(row+0.5)*RES
            for col in range(x0,x1+1):
                x=MIN+(col+0.5)*RES
                wb=((x-a[0])*vy-(y-a[1])*vx)/nz
                wc=(ux*(y-a[1])-uy*(x-a[0]))/nz
                if min(wb,wc)<-1e-6 or wb+wc>1.000001: continue
                z=a[2]+wb*uz+wc*vz
                i=row*N+col
                if z>heights[i]+1e-6:
                    heights[i],slopes[i]=z,slope
                elif abs(z-heights[i])<=1e-6:
                    slopes[i]=min(slopes[i],slope)
    free=[math.isfinite(z) and -0.01<=z<=0.91 and s<=0.25 for z,s in zip(heights,slopes)]
    terrain=free[:]
    for row in range(N):
        for col in range(N):
            i=row*N+col
            if not terrain[i]: continue
            for dc,dr in ((1,0),(-1,0),(0,1),(0,-1)):
                xx,yy=col+dc,row+dr
                if not (0<=xx<N and 0<=yy<N): free[i]=False
                else:
                    j=yy*N+xx
                    if not terrain[j] or abs(heights[i]-heights[j])>0.075: free[i]=False
    world=ET.parse(package/'worlds/robocon2027.world').getroot().find('world')
    field=ET.parse(package/'models/robocon2027_field/model.sdf').getroot().find('model')
    objects=[]
    for m in [field]+list(world.findall('model')):
        mp=list(map(float,m.findtext('pose','0 0 0 0 0 0').split()))
        for link in m.findall('link'):
            lp=list(map(float,link.findtext('pose','0 0 0 0 0 0').split()))
            for collision in link.findall('collision'):
                cp=list(map(float,collision.findtext('pose','0 0 0 0 0 0').split()))
                box=collision.find('geometry/box/size')
                sphere=collision.find('geometry/sphere/radius')
                if box is not None: sx,sy,sz=map(float,box.text.split())
                elif sphere is not None: sx=sy=sz=2*float(sphere.text)
                else: continue
                if any(abs(v)>1e-8 for v in mp[3:]+lp[3:]+cp[3:]):
                    raise ValueError('Rotated primitive requires oriented rasterization')
                cx,cy,cz=(mp[k]+lp[k]+cp[k] for k in range(3))
                objects.append((cx,cy,cz,sx,sy,sz))
    for i,ok in enumerate(free):
        if not ok: continue
        x,y=MIN+(i%N+0.5)*RES,MIN+(i//N+0.5)*RES
        z=heights[i]
        for cx,cy,cz,sx,sy,sz in objects:
            if abs(x-cx)<=sx/2+RES/2 and abs(y-cy)<=sy/2+RES/2 and cz+sz/2>z+0.03 and cz-sz/2<z+0.4:
                free[i]=False
                break
    output.mkdir(parents=True,exist_ok=True)
    stats={}
    for name,low,high in [('full_field',-0.01,0.91),('ground',-0.01,0.46),('l1',0.22,0.81),('l2',0.69,0.91)]:
        grid=bytearray(OCC for _ in heights)
        for i,ok in enumerate(free):
            if not ok:
                continue
            x=MIN+(i%N+0.5)*RES
            y=abs(MIN+(i//N+0.5)*RES)
            # Both maps cover the same ramp and its two waypoint footprints.
            transition=name in ('l1','l2') and -.39<=x<=1.09 and .55<=y<=2.95 and heights[i]>=.59
            grid[i]=FREE if low<=heights[i]<=high or transition else UNKNOWN
        pixels=b''.join(grid[r*N:(r+1)*N] for r in range(N-1,-1,-1))
        (output/(name+'.pgm')).write_bytes(f'P5\n{N} {N}\n255\n'.encode()+pixels)
        (output/(name+'.yaml')).write_text(f'image: {name}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{MIN}, {MIN}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',encoding='utf-8')
        stats[name]={str(v):grid.count(v) for v in [OCC,FREE,UNKNOWN]}
    (output/'generation_report.json').write_text(json.dumps({'source_triangles':len(triangles),'resolution':RES,'maps':stats,'notes':'Geometric walkability including simulation-only L2 ramps and shared transition cells.'},indent=2),encoding='utf-8')
    return heights,free,stats


if __name__=='__main__':
    package=Path(__file__).resolve().parents[1]
    _,_,stats=generate(package,Path(sys.argv[1]) if len(sys.argv)>1 else package/'maps')
    print(json.dumps(stats,indent=2))
