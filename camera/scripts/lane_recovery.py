"""Frame-local, unconfirmed geometric lane hypotheses; never a free-space assertion."""
import numpy as np
from scipy.spatial import cKDTree

LANE=.45
# Yellow center assumed 25 mm inside nominal road edge, pending track measurement.
EDGE_TO_FIRST=.20

def arrays(item):
    g=item.get("geometry")
    if not g:return None
    p=np.asarray(g["points_xy_m"],float);h=np.asarray(g["heading_rad"],float);k=np.asarray(g["curvature_inv_m"],float)
    if len(p)<8 or p.shape!=(len(h),2) or len(k)!=len(h) or not np.isfinite(np.c_[p,h,k]).all():return None
    return p,h,k

def recover(white,yellow,valid,resolution,topology="UNKNOWN"):
    if valid.ndim!=2 or resolution<=0:raise ValueError("invalid geometry")
    if topology not in ("UNKNOWN","STABLE","TRANSITION"):raise ValueError("invalid topology")
    if topology=="TRANSITION":return {"state":"TRANSITION_INHIBIT","hypotheses":[]}
    rows,cols=valid.shape
    sources=[(kind,i,a) for kind,items in (("WHITE",white),("YELLOW",yellow)) for i,item in enumerate(items) if (a:=arrays(item)) is not None]
    observed=[a for kind,i,a in sources if kind=="WHITE"]
    boundaries=[a for kind,i,a in sources if kind=="YELLOW"]
    observed_trees=[cKDTree(a[0]) for a in observed]
    boundary_trees=[cKDTree(a[0]) for a in boundaries]
    hypotheses=[]
    for kind,i,(p,h,k) in sources:
        normal=np.column_stack((-np.sin(h),np.cos(h)))
        # Source geometry does not depend on offset d. Compute lazily once.
        brackets=None
        for d in ([-LANE,LANE] if kind=="WHITE" else [-(EDGE_TO_FIRST+j*LANE) for j in range(3)]+[EDGE_TO_FIRST+j*LANE for j in range(3)]):
            # Offset singularity / reversal guard. No extrapolation along source.
            if np.any(1-d*k<=.20):continue
            q=p+d*normal
            segments=np.linalg.norm(np.diff(q,axis=0),axis=1)
            if np.any(segments<1e-5):continue
            # Nonlocal proximity guard for loops and self-crossings.
            pairs=cKDTree(q).query_pairs(.012)
            s=np.r_[0.,np.cumsum(segments)]
            if any(abs(s[a]-s[b])>.08 for a,b in pairs):continue
            rr=np.rint(rows-.5-q[:,0]/resolution).astype(int);cc=np.rint(cols/2-.5-q[:,1]/resolution).astype(int)
            inside=(rr>=0)&(rr<rows)&(cc>=0)&(cc<cols)
            visible=np.zeros(len(q),bool);visible[inside]=valid[rr[inside],cc[inside]]==255
            # Reject duplicate observed stripe; preserve competing hypotheses.
            if any(np.mean(tree.query(q)[0]<.06)>.65 for tree in observed_trees):continue
            # Reject crossing or contacting a known boundary; does not prove containment.
            if any(np.min(tree.query(q)[0])<.04 for tree in boundary_trees):continue
            # If a pair of opposite boundaries is observed, require local bracketing
            # wherever both are supported by nearby, similarly oriented samples.
            contradicted=False;bracketed=np.zeros(len(q),bool)
            if len(boundaries)>=2:
                if brackets is None:
                    sides=[]
                    tangent=np.column_stack((np.cos(h),np.sin(h)))
                    for (bp,bh,bk),tree in zip(boundaries,boundary_trees):
                        dist,idx=tree.query(p)
                        delta=bp[idx]-p
                        aligned=(np.abs(np.sum(delta*tangent,axis=1))<.08)&(np.cos(bh[idx]-h)>.85)&(dist<1.5)
                        side=np.sum(delta*normal,axis=1)
                        sides.append((side,aligned))
                    brackets=[]
                    for aa,valid_a in sides:
                        for bb,valid_b in sides:
                            check=valid_a&valid_b&(aa<-.04)&(bb>.04)
                            if np.any(check):brackets.append((aa,bb,check))
                for aa,bb,check in brackets:
                    bracketed|=check
                    if np.any(check&((d<=aa+.025)|(d>=bb-.025))):contradicted=True
            if contradicted:continue
            hypotheses.append({"source_kind":kind,"source_index":i,"offset_m":d,
                "points_xy_m":q.tolist(),"s_m":s.tolist(),
                "projected_in_valid_bev":visible.tolist(),
                "point_state":["INFERRED"]*len(q),
                "state":"UNCONFIRMED_OFFSET_HYPOTHESIS","lane_id":None,
                "topology":topology,"boundary_bracket_fraction":float(bracketed.mean()),
                "vehicle_feasibility":"UNKNOWN","free_space":"UNKNOWN",
                "offset_curvature_inv_m":(k/(1-d*k)).tolist()})
    # No averaging, selection or confirmation, even when two hypotheses agree.
    return {"state":"HYPOTHESES_ONLY" if hypotheses else "NO_HYPOTHESIS","hypotheses":hypotheses}
