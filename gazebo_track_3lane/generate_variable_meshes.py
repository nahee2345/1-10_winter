#!/usr/bin/env python3
"""Normal-light variable-lane track, reconstructed from the approved diagram.
Standard library only. Stations measure the 100 m reference loop, not every lane.
"""
from pathlib import Path
import json
import math

ROOT = Path(__file__).resolve().parent
V = [(132,944),(1340,944),(1340,275),(1258,110),(1132,110),(1088,220),(1134,480),(1048,652),(965,652),(903,443),(710,368),(844,688),(797,819),(653,819),(506,650),(381,234),(247,100),(132,183)]
R = [1.4,1.4,2.3,1.9,1.6,2.3,2.0,1.0,.95,1.2,.95,1.0,.95,2.0,4.0,4.0,1.7,2.0]
STEP=.005

def segments(scale):
    v=[((x-736)*scale,(944-y)*scale) for x,y in V]
    n=len(v); u=[]
    for i,(x,y) in enumerate(v):
        dx=v[(i+1)%n][0]-x; dy=v[(i+1)%n][1]-y; l=math.hypot(dx,dy)
        u.append((dx/l,dy/l))
    starts=[]; ends=[]; turns=[]
    for i,(x,y) in enumerate(v):
        a,b=u[i-1],u[i]
        t=math.atan2(a[0]*b[1]-a[1]*b[0],a[0]*b[0]+a[1]*b[1]); turns.append(t)
        cut=R[i]*math.tan(abs(t)/2)
        starts.append((x-cut*a[0],y-cut*a[1]));ends.append((x+cut*b[0],y+cut*b[1]))
    out=[]; s=0.
    for j in range(n):
        i=(j+1)%n; x,y=ends[j]; dx=starts[i][0]-x;dy=starts[i][1]-y
        l=dx*u[j][0]+dy*u[j][1]
        if l<=0: raise ValueError('Overlapping fillets')
        out.append((s,s+l,x,y,math.atan2(u[j][1],u[j][0]),0.,j));s+=l
        l=R[i]*abs(turns[i]);k=math.copysign(1/R[i],turns[i])
        out.append((s,s+l,*starts[i],math.atan2(u[j][1],u[j][0]),k,i));s+=l
    return s,out

def smooth(s,a,b):
    t=max(0.,min(1.,(s-a)/(b-a)))
    return t**3*(10-15*t+6*t*t),30*t*t*(1-t)**2/(b-a)

def geometry():
    lo,hi=.0185,.020
    for _ in range(55):
        mid=(lo+hi)/2
        if segments(mid)[0]<100:lo=mid
        else:hi=mid
    length,segs=segments((lo+hi)/2)
    assert abs(length-100)<1e-9
    straight=lambda i:next((a,b) for a,b,x,y,t,k,j in segs if k==0 and j==i)
    changes=[(86.1,92.1),straight(2),straight(5)]
    assert straight(17)[0]<changes[0][0]<changes[0][1]<straight(17)[1]
    stations=sorted(set([i*STEP for i in range(20000)]+[a for a,*_ in segs]+[s for c in changes for s in c]))
    rows=[];i=0
    for s in stations:
        while i+1<len(segs) and s>=segs[i][1]:i+=1
        a,b,x,y,t,k,j=segs[i]; ds=s-a; q=t+k*ds
        if k:x+=(math.sin(q)-math.sin(t))/k;y+=(math.cos(t)-math.cos(q))/k
        else:x+=ds*math.cos(t);y+=ds*math.sin(t)
        (m32,p32),(m21,p21),(m13,p13)=[smooth(s,*c) for c in changes]
        mid=.45*(m21-m13);dm=.45*(p21-p13)
        right=mid-.45*(m13-m32);dr=dm-.45*(p13-p32)
        rows.append((x,y,q,k,[(right,dr),(mid,dm),(.45,0.)]))
    return rows,segs,changes

def section(row):
    x,y,t,k,guides=row
    # Normal cross sections. Compensate for the slope of a taper so that the
    # stripe width perpendicular to its own tangent stays 30 / 50 mm to first order.
    def half(d,dp,w):return w/2*math.hypot(1.,dp/(1-k*d))
    white=[]
    for i,(d,dp) in enumerate(guides):
        h=half(d,dp,.030);lo,hi=d-h,d+h
        if i:lo=max(lo,(d+guides[i-1][0])/2)
        if i<2:hi=min(hi,(d+guides[i+1][0])/2)
        white.append((lo,hi))
    d,dp=guides[0];r=d-.25;hr=half(r,dp,.050)
    yellow=[(r-hr,r+hr),(.675,.725)]
    return [(r-hr,.725)],white,yellow

def mesh(path,rows,sections):
    n=len(rows); bands=len(sections[0]); lines=['# metres, +Z','vn 0 0 1'];verts=[]
    for j in range(bands):
        for row,sec in zip(rows,sections):
            x,y,t,_,_=row
            for d in sec[j]:
                px=x-d*math.sin(t);py=y+d*math.cos(t)
                verts.append((px,py));lines.append(f'v {px:.9f} {py:.9f} 0')
    faces=0
    for j in range(bands):
        base=2*n*j
        for i in range(n):
            a=base+2*i;b=base+2*((i+1)%n)
            for f in [(a,b,b+1),(a,b+1,a+1)]:
                p,q,r=[verts[i] for i in f]; area=(q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
                if area < -1e-10:raise ValueError(f'Inverted triangle: {path}, {i}, {area}')
                if area>1e-12:
                    lines.append('f '+' '.join(f'{i+1}//1' for i in f));faces+=1
    path.write_text('\n'.join(lines)+'\n',encoding='utf-8');return faces

def main():
    rows,segs,changes=geometry();sections=[section(r) for r in rows]
    dest=ROOT/'models/track_variable_100m/meshes';dest.mkdir(parents=True,exist_ok=True)
    counts={name:mesh(dest/(name+'.obj'),rows,[s[j] for s in sections]) for j,name in enumerate(('road','white','yellow'))}
    report={'reference_length_m':segs[-1][1],'longest_straight_m':max(b-a for a,b,x,y,t,k,j in segs if not k),'transitions_m':{'3_to_2':changes[0],'2_to_1':changes[1],'1_to_3':changes[2]},'min_guide_corner_radius_m':min(R)-.45,'samples':len(rows),'triangles':counts}
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()
