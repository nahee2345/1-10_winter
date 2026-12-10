"""Offline paired synthetic image benchmark, not Gazebo or hardware evidence."""
import json,time,sys
from pathlib import Path
import cv2,numpy as np
from lens_pipeline import Lens,calibration
from ground_bev import GroundBEV
from stripe_detector import detect
from directional_tracker import trace
from curve_geometry import analyse_paths
from lane_topology import inspect_both
from lane_recovery import recover
from local_lane_graph import LocalGraph,observations,combine
from maneuver_support import describe

def main(out):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    size,K,_=calibration();lens=Lens("nominal",str(Path(__file__).resolve().parents[1]/"config/calibration_nominal_synthetic.json"))
    rows=[]
    for brightness in (35,120,240):
        # Independently project known ground markings into ideal image.
        im=np.full(size[::-1]+(3,),max(3,brightness//12),np.uint8)
        a=np.deg2rad(35)
        for y,width,color in [(0,.03,(brightness,)*3),(.45,.03,(brightness,)*3),(-.45,.03,(brightness,)*3),(.65,.05,(0,int(brightness*.8),brightness)),(-.65,.05,(0,int(brightness*.8),brightness))]:
            x=np.linspace(.05,4,300)
            def uv(yy):
                z=x*np.cos(a)+.28*np.sin(a);v=.28*np.cos(a)-x*np.sin(a)
                return np.c_[K[0,2]-K[0,0]*yy/z,K[1,2]+K[1,1]*v/z]
            poly=np.vstack((uv(y-width/2),uv(y+width/2)[::-1]))
            cv2.fillPoly(im,[np.round(poly).astype(np.int32)],color)
        for mode in ("IDEAL","CALIBRATED"):
            start=time.perf_counter()
            rect=im if mode=="IDEAL" else lens.rectify(lens.inject(im))
            valid=np.full(size[::-1],255,np.uint8) if mode=="IDEAL" else lens.rect_valid
            obs=[];stats=[];tops=[]
            for scale,length,half,res in (("near",1.,.8,.0025),("wide",3.,1.5,.005)):
                bev=GroundBEV(K if mode=="IDEAL" else lens.K,size,.28,35,length,half,res)
                image,mask=bev.project(rect,valid);d=detect(image,mask,res,"bright")
                white=analyse_paths(trace(d["center"],mask,res)["paths"],d["center"],mask,res)
                yellow=analyse_paths(trace(d["yellow"],mask,res,expected_width=.05)["paths"],d["yellow"],mask,res)
                top=inspect_both(d["center"],d["yellow"],mask,res);tops.append(top)
                recover(white,yellow,mask,res,topology="TRANSITION" if top["state"]=="TRANSITION_SUSPECTED" else "UNKNOWN")
                o=observations(white,scale,"WHITE")+observations(yellow,scale,"YELLOW");obs.append(o)
                errors=[float(np.median(np.abs(p["points"][:,1]-np.round(p["points"][:,1]/.45)*.45))) for p in o if p["kind"]=="WHITE"]
                stats.append(dict(scale=scale,white_candidates=len(errors),median_nearest_stripe_error_m=float(np.median(errors)) if errors else None,valid_fraction=float(np.mean(mask==255))))
                cv2.imwrite(str(out/f"{brightness}_{mode}_{scale}.png"),image)
            merged,_=combine(*obs);g=LocalGraph().update(1,merged,(0,0,0),"fixture_static")
            describe(g,(0,0,0),tops[0]["center"]["junctions"],1)
            rows.append(dict(brightness=brightness,mode=mode,elapsed_ms=(time.perf_counter()-start)*1000,scales=stats))
            (out/"paired.json").write_text(json.dumps(rows,indent=2,allow_nan=False))
    # Missing candidates are retained as null, never zero error.
    print(json.dumps(rows,indent=2))
if __name__=="__main__":main(sys.argv[1])
