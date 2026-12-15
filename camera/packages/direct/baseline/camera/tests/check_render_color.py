"""Evaluation only: independently check rendered yellow stripes at known positions."""
import sys,json
from pathlib import Path
import numpy as np,cv2
def run(root,truth):
    root=Path(root);g=json.loads(Path(truth).read_text())
    p=np.asarray(g["center"]);n=np.asarray(g["normal"]);yaw=g["camera_yaw"]
    R=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
    rows=[]
    for i in range(3):
        im=cv2.imread(str(root/f"frame_{i}_IDEAL_wide_bev.png"))
        valid=cv2.imread(str(root/f"frame_{i}_IDEAL_wide_valid.png"),0)
        if im is None or valid is None:raise RuntimeError("missing actual frame")
        h,w=valid.shape
        for name,offset in [("left",np.asarray(g["left"])+.20),("right",np.asarray(g["right"])-.20)]:
            xy=(p+offset[:,None]*n-np.asarray(g["camera_xy"]))@R
            rr=np.rint(h-.5-xy[:,0]/.005).astype(int);cc=np.rint(w/2-.5-xy[:,1]/.005).astype(int)
            good=(rr>=0)&(rr<h)&(cc>=0)&(cc<w);rr=rr[good];cc=cc[good];good=valid[rr,cc]==255
            rgb=im[rr[good],cc[good]][:,::-1];hsv=cv2.cvtColor(rgb.reshape(-1,1,3),cv2.COLOR_RGB2HSV).reshape(-1,3) if len(rgb) else np.empty((0,3))
            yellow=(hsv[:,0]>=15)&(hsv[:,0]<=42)&(hsv[:,1]>=65)
            rows.append(dict(frame=i,side=name,samples=len(rgb),median_rgb=np.median(rgb,axis=0).tolist() if len(rgb) else None,yellow_fraction=float(yellow.mean()) if len(rgb) else None))
    (root/"render_color_check.json").write_text(json.dumps(rows,indent=2))
    print(json.dumps(rows,indent=2))
    # Diagnostic fixture gate, not perception accuracy; occluded points may reduce fraction.
    if not all(x["samples"]>=25 and x["yellow_fraction"]>=.5 for x in rows):raise RuntimeError("rendered boundary color mismatch or insufficient support")
if __name__=="__main__":run(*sys.argv[1:])
