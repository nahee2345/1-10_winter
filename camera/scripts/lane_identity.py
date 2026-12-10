"""Conservative, provisional lane identity and directed junction hypotheses."""
import numpy as np

def local_nodes(graph,pose,stamp):
    if pose is None or graph.get("state")!="OBSERVATION_GRAPH" or graph.get("stamp_ns")!=stamp:return []
    pose=np.asarray(pose,float)
    if pose.shape!=(3,) or not np.isfinite(pose).all():return []
    c,s=np.cos(pose[2]),np.sin(pose[2]);R=np.array([[c,-s],[s,c]])
    out=[]
    for n in graph["nodes"]:
        if n["kind"]!="WHITE" or n["state"]!="OBSERVED_CANDIDATE" or n["last_seen_ns"]!=stamp:continue
        p=(np.asarray(n["points_xy_m"],float)-pose[:2])@R
        h=np.asarray(n["heading_rad"],float)-pose[2]
        if len(p)<8 or p.shape!=(len(h),2) or not np.isfinite(np.c_[p,h]).all():continue
        out.append((n,p,h))
    return out

def classify(graph,pose,junctions,stamp):
    nodes=local_nodes(graph,pose,stamp)
    result=dict(stamp_ns=stamp,ego_lane_id=None,ego_lane_candidate_id=None,
        ego_state="UNKNOWN",reference_origin="camera_ground_projection",
        junctions=[],confirmed_lane_count=None,directed_successors_confirmed=False,
        diagnostic_only=True,free_space="UNKNOWN")
    if not nodes:return result
    eligible=[]
    for n,p,h in nodes:
        if n.get("scale")!="near":continue
        # Only observed near-anchored support. Do not project a stripe backwards
        # through the blind zone to claim a rear axle lane.
        if not (0<=p[0,0]<=.45 and abs(p[0,1])<=.16 and np.cos(h[0])>=.80):continue
        length=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
        if length<.18:continue
        eligible.append((n,p,h))
    if len(eligible)==1:
        n,p,h=eligible[0]
        result["ego_lane_candidate_id"]=n["id"]
        result["ego_state"]="PERSISTENT_NEAR_CANDIDATE" if n.get("consecutive_hits",0)>=3 else "NEW_NEAR_CANDIDATE"
    elif len(eligible)>1:result["ego_state"]="AMBIGUOUS_NEAR_CANDIDATES"
    for event in junctions:
        q=np.asarray(event["position_xy_m"],float)
        refs=[]
        for n,p,h in nodes:
            dist=np.linalg.norm(p-q,axis=1);i=int(np.argmin(dist))
            if dist[i]<=.075:
                refs.append((n["id"],float(h[i])))
        entry=dict(event,classification="UNKNOWN",reference_ids=[i for i,_ in refs],incoming_arms=[],outgoing_arms=[])
        if len(refs):
            hs=np.array([h for _,h in refs])
            if np.all(np.cos(hs-hs[0])>=.85):
                tangent=np.array([np.cos(hs).mean(),np.sin(hs).mean()])
                tangent/=np.linalg.norm(tangent)
                ambiguous=False
                for i,arm in enumerate(event["arms"]):
                    v=np.asarray(arm["direction_xy"],float);norm=np.linalg.norm(v)
                    if norm<.05 or not np.isfinite(norm):ambiguous=True;break
                    dot=float(v@tangent/norm)
                    if dot>=.35:entry["outgoing_arms"].append(i)
                    elif dot<=-.35:entry["incoming_arms"].append(i)
                    else:ambiguous=True
                ni,no=len(entry["incoming_arms"]),len(entry["outgoing_arms"])
                if not ambiguous and ni==1 and no in (2,3):entry["classification"]="SPLIT_CANDIDATE"
                elif not ambiguous and no==1 and ni in (2,3):entry["classification"]="MERGE_CANDIDATE"
        result["junctions"].append(entry)
    return result
