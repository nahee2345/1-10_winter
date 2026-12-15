"""V3 multi-target association in compensated odometry frame.
Global minimum cost with explicit misses; ambiguous assignments are withheld.
Merged/split clusters remain hazards rather than fabricated identities.
"""
from math import hypot,atan2,pi,isfinite
from c1_tracking import Track,angle_wrap
from c1_prediction_v2 import envelope_candidates

def assignment(cost):
    """Rectangular Hungarian, rows <= columns, finite costs. O(n^2*m)."""
    n=len(cost)
    if not n:return []
    m=len(cost[0])
    if n>m or any(len(row)!=m for row in cost):raise ValueError('invalid cost')
    u=[0.]*(n+1);v=[0.]*(m+1);p=[0]*(m+1);way=[0]*(m+1)
    for i in range(1,n+1):
        p[0]=i;j0=0;mins=[float('inf')]*(m+1);used=[False]*(m+1)
        while True:
            used[j0]=True;i0=p[j0];delta=float('inf');j1=0
            for j in range(1,m+1):
                if used[j]:continue
                cur=cost[i0-1][j-1]-u[i0]-v[j]
                if cur<mins[j]:mins[j]=cur;way[j]=j0
                if mins[j]<delta:delta=mins[j];j1=j
            for j in range(m+1):
                if used[j]:u[p[j]]+=delta;v[j]-=delta
                else:mins[j]-=delta
            j0=j1
            if p[j0]==0:break
        while True:
            j1=way[j0];p[j0]=p[j1];j0=j1
            if j0==0:break
    out=[-1]*n
    for j in range(1,m+1):
        if p[j]:out[p[j]-1]=j-1
    return out

def span(points):
    return hypot(max(x for x,y in points)-min(x for x,y in points),
                 max(y for x,y in points)-min(y for x,y in points))

class MultiTracker:
    def __init__(self,retention=.6,max_speed=7.):
        self.retention=retention;self.max_speed=max_speed
        self.tracks=();self.last_stamp=None;self.next_id=1
        self.turn_rates={};self.ambiguous_ids=set();self.overloaded=False
    def update(self,frame):
        now=frame.stamp
        if not isfinite(now) or (self.last_stamp is not None and now<=self.last_stamp):
            raise ValueError('non-monotonic frame')
        self.last_stamp=now
        old=[t for t in self.tracks if 0<now-t.stamp<=self.retention]
        cs=frame.clusters
        # Bound assignment cost; never drop a raw cluster. On overload retain
        # observations but suppress association and indicate degraded state.
        self.overloaded=len(old)>64 or len(cs)>64
        centers=[c.center for c in cs];spans=[span(c.points) for c in cs]
        miss=.85;invalid=100.
        costs=[]
        for t in old if not self.overloaded else ():
            dt=now-t.stamp;vx,vy=t.velocity or (0.,0.)
            px,py=t.center[0]+vx*dt,t.center[1]+vy*dt
            gate=min(1.5,.10+self.max_speed*dt) if t.velocity is None else min(.75,.12+2.8*dt)
            old_span=span(t.points)
            row=[]
            for j,(x,y) in enumerate(centers):
                d=hypot(x-px,y-py)
                # Shape is a soft cost only (viewpoint/occlusion changes span).
                row.append(.65*d/gate+.20*min(1.,abs(spans[j]-old_span)/.35) if d<=gate else invalid)
            costs.append(row+[miss]*len(old))
        assigned=assignment(costs);pairs={};ambiguous=set()
        for i,j in enumerate(assigned):
            if not 0<=j<len(cs) or costs[i][j]>=miss:continue
            c=costs[i][j]
            row_alt=min((v for k,v in enumerate(costs[i][:len(cs)]) if k!=j),default=miss)
            col_alt=min((costs[k][j] for k in range(len(old)) if k!=i),default=miss)
            if min(row_alt,col_alt)-c<.09:
                ambiguous.add(old[i].id);continue
            pairs[j]=i
        new=[];turn={}
        for j,c in enumerate(cs):
            if j not in pairs:
                new.append(Track(self.next_id,c.points,centers[j],now,None,1))
                self.next_id+=1;continue
            t=old[pairs[j]];dt=now-t.stamp
            if dt<.025:
                vel=t.velocity
            else:
                vel=tuple((b-a)/dt for a,b in zip(t.center,centers[j]))
                if hypot(*vel)>self.max_speed:vel=None
            omega=None
            if vel is not None and t.velocity is not None and dt>=.025:
                if min(hypot(*vel),hypot(*t.velocity))>.25:
                    w=angle_wrap(atan2(vel[1],vel[0])-atan2(t.velocity[1],t.velocity[0]))/dt
                    if abs(w)<=6.:
                        prev=self.turn_rates.get(t.id)
                        omega=w if prev is None else .65*w+.35*prev
                vel=tuple(.7*a+.3*b for a,b in zip(vel,t.velocity))
            if omega is not None:turn[t.id]=omega
            new.append(Track(t.id,c.points,centers[j],now,vel,t.hits+1))
        matched=set(pairs.values())
        for i,t in enumerate(old):
            if i not in matched:
                new.append(t)
                if t.id in self.turn_rates:turn[t.id]=self.turn_rates[t.id]
        self.tracks=tuple(new);self.turn_rates=turn;self.ambiguous_ids=ambiguous
        return self.tracks

def self_test():
    from c1_tracking import ScanFrame,Cluster
    assert assignment([[.1,.2],[.11,10.]])==[1,0]
    def f(t,*p):return ScanFrame(t,tuple(Cluster((x,)) for x in p),1.,0.)
    tr=MultiTracker()
    old=tr.update(f(0.,(1.,0.),(1.,.45)))
    new=tr.update(f(.1,(1.2,.45),(1.2,0.)))
    assert new[0].id==old[1].id and new[1].id==old[0].id
    tr=MultiTracker()
    ids={t.id for t in tr.update(f(0.,(1.,-.04),(1.,.04)))}
    out=tr.update(f(.1,(1.,0.)))
    assert ids.issubset({t.id for t in out}) and len(out)==3
    assert tr.update(f(.8))==()
    # Fourteen distributed vehicles; reversed measurement order must not
    # change IDs in this unambiguous synthetic motion.
    tr=MultiTracker()
    pts=[(1.+(i//3)*.7,(i%3-1)*.45) for i in range(14)]
    old=tr.update(f(0.,*pts))
    new=tr.update(f(.1,*[(x+.1,y) for x,y in reversed(pts)]))
    assert len(new)==14 and [t.id for t in new]==[t.id for t in reversed(old)]
    tr=MultiTracker()
    out=tr.update(f(0.,*((i*.5,0.) for i in range(65))))
    assert tr.overloaded and len(out)==65
    print('V3 global assignment, ambiguity, retention and overload checks passed')
if __name__=='__main__':self_test()
