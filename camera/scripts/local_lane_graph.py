"""Bounded frame-local/temporal observation graph. No ground truth or drive authority."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import linear_sum_assignment

def transform(p,pose):
    x,y,yaw=pose
    c,s=np.cos(yaw),np.sin(yaw)
    return np.asarray(p)@np.array([[c,s],[-s,c]])+np.array([x,y])

def observations(items,scale,kind):
    out=[]
    for item in items:
        g=item.get("geometry")
        if not g:continue
        p=np.asarray(g["points_xy_m"],float)
        h=np.asarray(g["heading_rad"],float)
        if len(p)<8 or not np.isfinite(np.c_[p,h]).all():continue
        out.append(dict(points=p,heading=h,kind=kind,scale=scale,component=item["component"]))
    return out

def match_cost(a,b,tree=None):
    if a["kind"]!=b["kind"]:return np.inf
    p,q=a["points"],b["points"]
    if len(p)<8 or len(q)<8:return np.inf
    d,j=(tree if tree is not None else cKDTree(q)).query(p)
    good=(d<.075)&(np.cos(a["heading"]-b["heading"][j])>.85)
    # Minimum overlap length, not only one crossing.
    overlap=np.sum(np.linalg.norm(np.diff(p,axis=0),axis=1)*(good[:-1]&good[1:]))
    if overlap<.12 or good.mean()<.25:return np.inf
    return float(np.median(d[good])+.03*(1-good.mean()))

def combine(near,wide):
    # Associate only mutually unique candidates; preserve wide and near separately.
    result=list(near);links=[]
    trees=[cKDTree(b['points']) for b in wide]
    costs=np.array([[np.isfinite(match_cost(a,b,trees[j])) for j,b in enumerate(wide)] for a in near],dtype=bool).reshape(len(near),len(wide))
    for j,b in enumerate(wide):
        hits=np.flatnonzero(costs[:,j])
        if len(hits)==1:
            i=hits[0]
            reverse=np.flatnonzero(costs[i])
            if len(reverse)==1:
                links.append({"near_index":int(i),"wide_component":b["component"],"state":"SAME_STRIPE_CANDIDATE"})
                result[i]=dict(result[i],wide_points=b["points"],wide_heading=b["heading"])
                continue
        result.append(dict(b,association="AMBIGUOUS_OR_WIDE_ONLY"))
    return result,links

class LocalGraph:
    def __init__(self,ttl=.30):
        self.ttl_ns=int(ttl*1e9);self.tracks={};self.counter=0;self.epoch=0;self.last=None
    def reset(self):
        self.tracks.clear();self.epoch+=1;self.last=None
    def update(self,stamp,obs,pose,frame,position_sigma=None):
        if self.last is not None and stamp<=self.last:
            self.reset()
            return self.empty(stamp,"TIME_RESET")
        if pose is None or frame not in ("odom","fixture_static") or not np.isfinite(pose).all():
            self.reset();return self.empty(stamp,"POSE_UNAVAILABLE")
        self.previous_stamp=self.last
        self.last=stamp
        self.tracks={i:a for i,a in self.tracks.items() if stamp-a["last_seen"]<=self.ttl_ns}
        cur=[]
        for a in obs:
            b=dict(a,points=transform(a["points"],pose),heading=a["heading"]+pose[2])
            if "wide_points" in a:b.update(wide_points=transform(a["wide_points"],pose),wide_heading=a["wide_heading"]+pose[2])
            cur.append(b)
        ids=list(self.tracks);cost=np.full((len(cur),len(ids)),1e6)
        track_trees={k:cKDTree(self.tracks[k]['points']) for k in ids}
        cur_trees=[cKDTree(a['points']) for a in cur]
        for i,a in enumerate(cur):
            for j,k in enumerate(ids):
                c=match_cost(a,self.tracks[k],track_trees[k])
                if np.isfinite(c):cost[i,j]=c
        chosen={}
        if cost.size:
            ii,jj=linear_sum_assignment(cost)
            for i,j in zip(ii,jj):
                # Do not force ID exchange in ambiguous overlaps.
                if cost[i,j]>=1e6:continue
                if np.sum(cost[i,:]<1e6)!=1 or np.sum(cost[:,j]<1e6)!=1:continue
                chosen[i]=ids[j]
        observed_ids=set();assigned=[]
        for i,a in enumerate(cur):
            k=chosen.get(i)
            if k is None:self.counter+=1;k=self.counter
            observed_ids.add(k);assigned.append(k)
            prior=self.tracks.get(k,{})
            streak=prior.get("consecutive_hits",0)+1 if prior.get("last_seen")==getattr(self,"previous_stamp",None) else 1
            self.tracks[k]=dict(a,last_seen=stamp,hits=prior.get("hits",0)+1,consecutive_hits=streak)
        nodes=[]
        for k,a in self.tracks.items():
            age=stamp-a["last_seen"]
            fresh=k in observed_ids
            nodes.append({"id":k,"kind":a["kind"],"state":"OBSERVED_CANDIDATE" if fresh else "HISTORICAL_UNCONFIRMED",
                          "last_seen_ns":a["last_seen"],"valid_until_ns":a["last_seen"]+self.ttl_ns,
                          "age_ns":age,"hits":a["hits"],"consecutive_hits":a["consecutive_hits"],"scale":a["scale"],"points_xy_m":a["points"].tolist(),
                          "heading_rad":a["heading"].tolist(),"wide_points_xy_m":a["wide_points"].tolist() if "wide_points" in a else None,
                          "position_sigma_m":position_sigma if fresh else None,"free_space":"UNKNOWN","successors":[]})
        # Adjacency proposals only for co-observed parallel center stripes.
        edges=[]
        for i,a in enumerate(cur):
            if a["kind"]!="WHITE":continue
            for j in range(i+1,len(cur)):
                b=cur[j]
                if b["kind"]!="WHITE":continue
                d,k=cur_trees[j].query(a["points"])
                tang=np.column_stack((np.cos(a["heading"]),np.sin(a["heading"])))
                delta=b["points"][k]-a["points"]
                side=np.sum(delta*np.column_stack((-tang[:,1],tang[:,0])),axis=1)
                ok=(np.abs(np.abs(side)-.45)<.075)&(np.abs(np.sum(delta*tang,axis=1))<.08)&(np.cos(a["heading"]-b["heading"][k])>.85)
                overlap=np.sum(np.linalg.norm(np.diff(a["points"],axis=0),axis=1)*(ok[:-1]&ok[1:]))
                if overlap>=.15:
                    # IDs assigned in current order, not necessarily contiguous.
                    edges.append({"lane_ids":[assigned[i],assigned[j]],"state":"ADJACENCY_CANDIDATE","spacing_m":float(np.median(np.abs(side[ok]))),"overlap_m":float(overlap)})
        return {"state":"OBSERVATION_GRAPH","stamp_ns":stamp,"frame":frame,"epoch":self.epoch,
                "nodes":nodes,"adjacency_candidates":edges,"confirmed_lane_count":None,
                "directed_successors_confirmed":False,"free_space":"UNKNOWN"}
    def empty(self,stamp,state):
        return {"state":state,"stamp_ns":stamp,"epoch":self.epoch,"nodes":[],"adjacency_candidates":[],"free_space":"UNKNOWN"}
