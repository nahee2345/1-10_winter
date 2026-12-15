"""C1-only moving-ego perception. No encoder, IMU, command, map or truth.
An all-moving scene has no observable absolute ego motion. Track and TTC
are relative to the changing ego axes; turn/occlusion uncertainty is retained.
Never equate no observed conflict with a clear path or authorize actuation.
"""
from math import cos,sin,pi,hypot,isfinite,inf,atan2
from statistics import median
from c1_core import Scan,MIN_RANGE,MAX_RANGE
from c1_tracking import Cluster,ScanFrame
from c1_multi_tracker import MultiTracker
from c1_perception import valid_geometry

# Provisional mounted model dimensions at scan plane, rear axle coordinates.
# Power top nearly intersects scan plane; treat any intersected bearing unknown.
# Replace with surveyed mask on real hardware, never assume rear visibility.
MOUNT_X=.225
# XYZ bounds from the approved proxy model. Margin in Z covers provisional
# mounting/beam thickness, not measured pitch/roll. Candidate scan heights
# may change the mask, but a masked bearing is always UNKNOWN.
PROXY_BOXES=((.095,.195,-.065,.015,.0525,.0975),
             (.150,.220,-.005,.045,.0375,.0725),
             (.1235,.1335,-.005,.005,.025,.255))
def mount_shadows(height_mm=104.8):
    z=height_mm/1000-.0335
    if not 100<=height_mm<=120:raise ValueError('unsupported mount height')
    return tuple(b[:4] for b in PROXY_BOXES if b[4]-.004<=z<=b[5]+.004)
SHADOWS=mount_shadows()
NOMINAL=(-.04,.30,.0945)
CONSERVATIVE=(-.12,.377,.0945)

def shadow(a,boxes=SHADOWS):
    for x0,x1,y0,y1 in boxes:
        lo,hi=0.,12.
        for p,v,mn,mx in ((MOUNT_X,cos(a),x0,x1),(0.,sin(a),y0,y1)):
            if abs(v)<1e-10:
                if not mn<=p<=mx:lo,hi=1.,0.;break
            else:
                u,w=(mn-p)/v,(mx-p)/v
                lo=max(lo,min(u,w));hi=min(hi,max(u,w))
        if lo<=hi:return True
    return False

def clusters(scan,boxes=SHADOWS):
    groups=[];cur=[];gap=0;masked=0;valid=0
    for i,r in enumerate(scan.ranges):
        a=scan.angle_min+i*scan.angle_increment
        if shadow(a,boxes):
            masked+=1
            if cur:groups.append(cur);cur=[]
            gap=0;continue
        if not isfinite(r) or not MIN_RANGE<=r<=MAX_RANGE:
            # Bridge at most two invalid dropped rays, never a no-return ray.
            gap+=1
            if r==inf or gap>2:
                if cur:groups.append(cur);cur=[]
            continue
        valid+=1;p=(MOUNT_X+r*cos(a),r*sin(a),r,i)
        if cur:
            q=cur[-1];step=i-q[3]
            limit=max(.055,2.8*min(r,q[2])*abs(scan.angle_increment)*step)
            if step>3 or hypot(p[0]-q[0],p[1]-q[1])>limit:
                groups.append(cur);cur=[]
        cur.append(p);gap=0
    if cur:groups.append(cur)
    if len(groups)>1 and groups[0][0][3]==0 and groups[-1][-1][3]==len(scan.ranges)-1:
        a,b=groups[0][0],groups[-1][-1]
        if hypot(a[0]-b[0],a[1]-b[1])<=max(.055,2.8*min(a[2],b[2])*abs(scan.angle_increment)):
            groups[0]=groups.pop()+groups[0]
    return ScanFrame(scan.stamp,tuple(Cluster(tuple((p[0],p[1]) for p in g)) for g in groups),
                     valid/len(scan.ranges),masked/len(scan.ranges))

def point_ttc(p,v,body,pad,horizon=1.):
    lo,hi,w=body;entry,exit=0.,horizon
    for x,u,a,b in ((p[0],v[0],lo-pad,hi+pad),(p[1],v[1],-w-pad,w+pad)):
        if abs(u)<1e-9:
            if not a<=x<=b:return None
        else:
            l,r=(a-x)/u,(b-x)/u
            entry=max(entry,min(l,r));exit=min(exit,max(l,r))
            if entry>exit:return None
    return entry

def earliest(points,v,body,pad,horizon=1.):
    hits=[t for p in points if (t:=point_ttc(p,v,body,pad,horizon)) is not None]
    return min(hits) if hits else None

class RelativeC1:
    def __init__(self,boxes=SHADOWS):
        self.boxes=tuple(boxes);self.tracker=MultiTracker(retention=.3)
        self.hist={};self.last=None;self.evidence={};self.previous_velocity={}
    def ingest(self,scan,acquisition_s=0.):
        if not isfinite(acquisition_s) or not 0<=acquisition_s<=.2:raise ValueError('invalid acquisition period')
        if not valid_geometry(scan) or (self.last is not None and scan.stamp<=self.last):raise ValueError('invalid scan')
        now=scan.stamp;dt=None if self.last is None else now-self.last
        if dt is not None and dt>.25:self.tracker=MultiTracker(retention=.3);self.hist={};self.evidence={};self.previous_velocity={}
        f=clusters(scan,self.boxes);tracks=self.tracker.update(f);self.last=now
        old=self.hist;old_evidence=self.evidence;old_velocity=self.previous_velocity;self.previous_velocity={};self.hist={};self.evidence={};objects=[];nominal=[];possible=[]
        for t in tracks:
            age=now-t.stamp
            h=old.get(t.id,[])
            fresh=abs(age)<1e-8
            if fresh:
                h=(h+[(now,t.center,min(hypot(max(NOMINAL[0]-x,0.,x-NOMINAL[1]),max(abs(y)-NOMINAL[2],0.)) for x,y in t.points))])[-5:]
            self.hist[t.id]=h
            # Require multiple consistent observations; use median pairwise
            # apparent velocities, not one centroid jump from changing surfaces.
            vv=[]
            for a,b in zip(h,h[1:]):
                d=b[0]-a[0]
                if .025<=d<=.25:vv.append(((b[1][0]-a[1][0])/d,(b[1][1]-a[1][1])/d))
            v=None;spread=None
            if len(vv)>=2:
                m=(median(q[0] for q in vv),median(q[1] for q in vv))
                spread=max(hypot(q[0]-m[0],q[1]-m[1]) for q in vv)
                if spread<=.45 and hypot(*m)<=7.:v=m
            # Immediate observed footprint intersection is never gated by track age/hits.
            observed=earliest(t.points,(0.,0.),NOMINAL,.035,0.) if fresh else None
            # Approximate per-object scan-end alignment from the previous
            # confirmed apparent velocity only. Raw returns are never changed.
            # This is NOT ego rotation compensation or global scan deskew.
            q=old_velocity.get(t.id)
            corrected=t.points
            if fresh and q is not None and v is not None and hypot(q[0]-v[0],q[1]-v[1])<=.45 and acquisition_s>0:
                aligned=[]
                for x,y in t.points:
                    angle=atan2(y,x-MOUNT_X)
                    progress=((angle-scan.angle_min)*(1 if scan.angle_increment>0 else -1))%(2*pi)
                    f=min(1.,max(0.,progress/(abs(scan.angle_increment)*(len(scan.ranges)-1))))
                    lag=acquisition_s*(1-f)
                    aligned.append((x+q[0]*lag,y+q[1]*lag))
                corrected=tuple(aligned)
            if fresh and v is not None:self.previous_velocity[t.id]=v
            raw_prediction=earliest(t.points,v,NOMINAL,.035) if fresh and v is not None else None
            prediction=earliest(corrected,v,NOMINAL,.035) if fresh and v is not None else None
            # Do not promote a centroid jump or rotating side surface into
            # nominal collision. Require decreasing body gap plus repeated
            # TTC evidence. Immediate observed overlap bypasses persistence.
            decreasing=False
            if len(h)>=3:
                rates=[(a[2]-b[2])/(b[0]-a[0]) for a,b in zip(h,h[1:]) if .025<=b[0]-a[0]<=.25]
                decreasing=len(rates)>=2 and median(rates)>.08
            candidate=prediction is not None and decreasing
            streak=(old_evidence.get(t.id,0)+1) if candidate else 0
            self.evidence[t.id]=streak
            n=observed if observed is not None else prediction if candidate and streak>=2 else None
            # Larger footprint and uncertainty remain a distinct warning.
            p=earliest(t.points,v or (0.,0.),CONSERVATIVE,.045+min(.10,age*.2),1.)
            if not fresh or v is None:
                # Unknown motion, not a fabricated zero velocity. Near unresolved
                # object gets review, no predicted TTC assigned from guessed speed.
                near=min(hypot(max(-.12-x,0.,x-.377),max(abs(y)-.0945,0.)) for x,y in t.points)
                if near<=1.0 and p is None:p=0.
            if n is not None:nominal.append(n)
            if p is not None or prediction is not None or raw_prediction is not None:possible.append(0. if p is None else p)
            objects.append(dict(id=t.id,points=t.points,center=t.center,fresh=fresh,hits=t.hits,
                apparent_velocity_mps=v,velocity_spread_mps=spread,nominal_ttc_s=n,
                possible_review=p is not None or prediction is not None or raw_prediction is not None,raw_predicted_ttc_s=raw_prediction,relative_time_alignment_applied=corrected is not t.points,observed_overlap=observed is not None,closing_evidence=decreasing,confirmation_streak=streak,age_s=age))
        return dict(stamp=now,objects=objects,masked_fraction=f.masked_fraction,
          nominal_ttc_s=min(nominal,default=None),possible_review=bool(possible or nominal),
          health='DEGRADED' if self.tracker.overloaded or not f.clusters or (dt is not None and dt>.15) else 'RECEIVING',
          ego_pose=None,ego_motion_observable=False,velocity_frame='apparent_moving_ego',
          relative_time_alignment_objects=sum(o['relative_time_alignment_applied'] for o in objects),deskew_applied=False,absolute_velocity_available=False,visibility_verified=False,
          overtake_allowed=False,lane_change_allowed=False,risk='OBSERVED_OR_RELATIVE_CONFLICT' if nominal else 'UNKNOWN_REVIEW')

def self_test():
    def scan(t,r,y=0.):
        a=[inf]*500
        if y==0.:
            for i in range(247,254):a[i]=r
        else:
            from math import atan2
            j=round((atan2(y,r)+pi)*500/(2*pi));a[j]=hypot(r,y)
        return Scan(a,-pi,2*pi/500,t)
    q=RelativeC1(boxes=())
    for i in range(5):r=q.ingest(scan(i*.1,1.-.15*i))
    assert r['nominal_ttc_s'] is not None and not r['overtake_allowed']
    assert r['ego_pose'] is None and not r['ego_motion_observable']
    q=RelativeC1(boxes=())
    for i in range(5):r=q.ingest(scan(i*.1,1.-.1*i,.45))
    assert r['nominal_ttc_s'] is None
    assert shadow(pi) and not shadow(0.)
    assert len(mount_shadows(120.))<len(mount_shadows(104.8))
    assert sum(shadow(i*pi/180,mount_shadows(120.)) for i in range(360))<sum(shadow(i*pi/180) for i in range(360))
    assert abs(point_ttc((1.,0.),(-1.,0.),NOMINAL,.035)-.665)<1e-9
    print('C1-only closing, adjacent, shadow and unknown-pose checks PASS')
if __name__=='__main__':self_test()
