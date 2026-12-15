"""Replay actual Gazebo frames through offline perception; no simulator truth input."""
import argparse,json,time
from pathlib import Path
import cv2,numpy as np
from lens_pipeline import Lens,calibration
from ground_bev import GroundBEV
from stripe_detector import detect
from directional_tracker import trace,overlay
from curve_geometry import analyse_paths
from lane_topology import inspect_both
from lane_recovery import recover
from local_lane_graph import LocalGraph,observations,combine
from maneuver_support import describe
from lane_identity import classify

def run(directory,straight,polarity='bright'):
    root=Path(directory);files=sorted(root.glob("frame_*.ppm"))
    if len(files)!=3:raise RuntimeError("three actual frames required")
    stamps=[int(s.split()[1]) for s in (root/"frames.tsv").read_text().splitlines()]
    if len(stamps)!=3 or any(b<=a for a,b in zip(stamps,stamps[1:])):raise RuntimeError("bad stamps")
    size,K,_=calibration()
    lens=Lens("nominal",str(Path(__file__).resolve().parents[1]/"config/calibration_nominal_synthetic.json"))
    reports=[];failure=False
    for mode in ("IDEAL","CALIBRATED"):
        bevs={name:GroundBEV(K if mode=="IDEAL" else lens.K,size,.28,35.,length,half,res) for name,length,half,res in [("near",1.,.8,.0025),("wide",3.,1.5,.005)]}
        graph=LocalGraph()
        for f,stamp in zip(files,stamps):
            im=cv2.imread(str(f))
            if im is None or im.shape[:2]!=size[::-1]:raise RuntimeError("bad frame")
            start=time.perf_counter()
            rect=im if mode=="IDEAL" else lens.rectify(lens.inject(im))
            valid=np.full(size[::-1],255,np.uint8) if mode=="IDEAL" else lens.rect_valid
            lens_ms=(time.perf_counter()-start)*1000
            obs=[];scales=[];images=[];tops=[]
            for scale,b in bevs.items():
                t0=time.perf_counter();a,m=b.project(rect,valid);res=b.resolution
                t1=time.perf_counter()
                d=detect(a,m,res,polarity);t2=time.perf_counter()
                white=analyse_paths(trace(d["center"],m,res)["paths"],d["center"],m,res)
                yellow=analyse_paths(trace(d["yellow"],m,res,expected_width=.05)["paths"],d["yellow"],m,res)
                t3=time.perf_counter()
                top=inspect_both(d["center"],d["yellow"],m,res);tops.append(top)
                t4=time.perf_counter()
                recover(white,yellow,m,res,topology="TRANSITION" if top["state"]=="TRANSITION_SUSPECTED" else "UNKNOWN")
                t5=time.perf_counter()
                o=observations(white,scale,"WHITE")+observations(yellow,scale,"YELLOW");obs.append(o)
                paths=[x["geometry"] for x in white if x["geometry"]]
                scales.append(dict(scale=scale,stage_ms=dict(bev=(t1-t0)*1000,segmentation=(t2-t1)*1000,tracking_and_spline=(t3-t2)*1000,topology=(t4-t3)*1000,recovery=(t5-t4)*1000),white_candidates=len(paths),yellow_candidates=sum(x["geometry"] is not None for x in yellow),valid_fraction=float(np.mean(m==255)),paths=paths,yellow_paths=[x["geometry"] for x in yellow if x["geometry"]],topology=top))
                images.append((scale,a,m,d,paths))
            graph_start=time.perf_counter()
            merged,_=combine(*obs);g=graph.update(stamp,merged,(0,0,0),"fixture_static")
            diag=describe(g,(0,0,0),tops[0]["center"]["junctions"],stamp)
            identity=classify(g,(0,0,0),[j for t in tops for j in t['center']['junctions']],stamp)
            elapsed=(time.perf_counter()-start)*1000
            # Evaluation uses known straight fixture only, AFTER perception.
            if straight:
                for entry in scales:
                    p=[np.asarray(q["points_xy_m"]) for q in entry["paths"]]
                    errors=[float(np.median(np.min(np.abs(q[:,1,None]-np.array([-.45,0,.45])[None,:]),axis=1))) for q in p]
                    center=any(abs(float(np.median(q[:,1])))<.05 for q in p)
                    entry["median_nearest_marking_error_m"]=float(np.median(errors)) if errors else None
                    entry["center_candidate_found"]=center
                    if (not center or not errors or max(errors)>.05 or len(p)!=3):failure=True
            reports.append(dict(mode=mode,polarity=polarity,stamp_ns=stamp,frame=f.name,processing_ms=elapsed,lens_ms=lens_ms,graph_ms=(time.perf_counter()-graph_start)*1000,scales=scales,graph_nodes=len(g["nodes"]),lane_identity=identity,maneuver_state=diag["state"]))
            for scale,a,m,d,paths in images:
                prefix=f"{f.stem}_{mode}_{scale}"
                cv2.imwrite(str(root/(prefix+"_bev.png")),a)
                cv2.imwrite(str(root/(prefix+"_valid.png")),m)
                cv2.imwrite(str(root/(prefix+"_mask.png")),d["center"])
                cv2.imwrite(str(root/(prefix+"_yellow_mask.png")),d["yellow"])
                cv2.imwrite(str(root/(prefix+"_center_raw.png")),d["center_raw"])
                cv2.imwrite(str(root/(prefix+"_yellow_raw.png")),d["yellow_raw"])
                cv2.imwrite(str(root/(prefix+"_overlay.png")),overlay(a,paths,bevs[scale].resolution))
            (root/"perception.json").write_text(json.dumps(reports,indent=2,allow_nan=False))
    print(json.dumps([{**{k:v for k,v in a.items() if k!="scales"},"scales":[{k:v for k,v in b.items() if k!="paths"} for b in a["scales"]]} for a in reports],indent=2))
    if failure:raise RuntimeError("straight near/wide center, candidate count or 50 mm diagnostic bound failed")
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("directory");p.add_argument("--straight",action="store_true");p.add_argument("--polarity",choices=["bright","dark"],default="bright");a=p.parse_args();run(a.directory,a.straight,a.polarity)
