"""Camera-only maneuver geometry diagnostics. Never authorizes a maneuver."""
import numpy as np
from scipy.spatial import cKDTree

def arc(p):
    return np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]

def describe(graph,pose,junctions,stamp):
    base={"stamp_ns":stamp,"frame":graph.get("frame"),"epoch":graph.get("epoch"),
          "diagnostic_only":True,"maneuver_permission":"NOT_EVALUATED","free_space":"UNKNOWN",
          "ego_lane_id":None,"lanes":[],"adjacent_pairs":[]}
    if pose is None or graph.get("state")!="OBSERVATION_GRAPH" or graph.get("stamp_ns")!=stamp:
        return dict(base,state="UNAVAILABLE")
    pose=np.asarray(pose,float)
    if pose.shape!=(3,) or not np.isfinite(pose).all():return dict(base,state="UNAVAILABLE")
    c,s=np.cos(pose[2]),np.sin(pose[2])
    R=np.array([[c,-s],[s,c]])
    current={}
    for n in graph["nodes"]:
        if n["kind"]!="WHITE" or n["state"]!="OBSERVED_CANDIDATE" or n["last_seen_ns"]!=stamp:continue
        p=(np.asarray(n["points_xy_m"])-pose[:2])@R
        h=np.asarray(n["heading_rad"])-pose[2]
        if len(p)<8 or not np.isfinite(np.c_[p,h]).all():continue
        a=arc(p)
        if a[-1]<.12 or np.any(np.diff(a)<=1e-6):continue
        k=np.gradient(np.unwrap(h),a)
        if not np.isfinite(k).all():continue
        eligible=np.flatnonzero((p[:,0]>=0)&(np.cos(h)>.7))
        anchor=int(eligible[np.argmin(np.linalg.norm(p[eligible],axis=1))]) if eligible.size else None
        anchor_gap=float(np.linalg.norm(p[anchor])) if anchor is not None else None
        # Candidate transition distance is along the observed stripe from its
        # first sample, NOT from the vehicle or a guaranteed physical lane end.
        js=[]
        for j in junctions:
            q=np.asarray(j["position_xy_m"])
            i=int(np.argmin(np.linalg.norm(p-q,axis=1)))
            if np.linalg.norm(p[i]-q)<.075:js.append(float(a[i]))
        item={"lane_id":n["id"],"coordinate_origin":"camera_ground_projection",
              "observed_length_m":float(a[-1]),"first_xy_m":p[0].tolist(),"last_xy_m":p[-1].tolist(),
              "forward_anchor_xy_m":p[anchor].tolist() if anchor is not None else None,
              "anchor_gap_m":anchor_gap,"observed_length_after_anchor_m":float(a[-1]-a[anchor]) if anchor is not None else None,
              "peak_abs_curvature_inv_m":float(np.max(np.abs(k))),
              "junction_candidate_s_from_first_m":min(js) if js else None,
              "physical_lane_end_distance_m":None,"usable_width_m":None,
              "wide_observed_length_m":float(arc(np.asarray(n["wide_points_xy_m"]))[-1]) if n.get("wide_points_xy_m") else None,
              "valid_until_ns":n["valid_until_ns"],"free_space":"UNKNOWN"}
        base["lanes"].append(item);current[n["id"]]=(p,h,a)
    for e in graph["adjacency_candidates"]:
        i,j=e["lane_ids"]
        if i not in current or j not in current:continue
        p,h,a=current[i];q,g,b=current[j]
        dist,idx=cKDTree(q).query(p)
        tangent=np.column_stack((np.cos(h),np.sin(h)))
        normal=np.column_stack((-np.sin(h),np.cos(h)))
        delta=q[idx]-p;side=np.sum(delta*normal,axis=1)
        good=(np.abs(np.abs(side)-.45)<.075)&(np.abs(np.sum(delta*tangent,axis=1))<.08)&(np.cos(h-g[idx])>.85)
        # Only contiguous overlap counts; gaps must not inflate available length.
        runs=np.split(np.flatnonzero(good),np.where(np.diff(np.flatnonzero(good))>1)[0]+1)
        runs=[r for r in runs if len(r)>1 and a[r[-1]]-a[r[0]]>=.15]
        for r in runs:
            if np.any(np.sign(side[r])!=np.sign(side[r[0]])):continue
            base["adjacent_pairs"].append({"source_lane_id":i,"target_lane_id":j,
                "target_side":"LEFT" if side[r[0]]>0 else "RIGHT",
                "source_s_interval_m":[float(a[r[0]]),float(a[r[-1]])],
                "contiguous_overlap_m":float(a[r[-1]]-a[r[0]]),
                "spacing_m":float(np.median(np.abs(side[r]))),
                "state":"GEOMETRIC_CANDIDATE","safe_change_length_m":None})
    base["state"]="GEOMETRY_ONLY" if base["lanes"] else "NO_CURRENT_OBSERVATION"
    base["topology_state"]=graph.get("topology_state","UNKNOWN")
    return base
