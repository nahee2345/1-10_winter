import argparse, json
from pathlib import Path
import cv2
import numpy as np

SIZE=(1920,1200)
PATTERN=(9,6)
SQUARE=.03

def object_points():
    p=np.zeros((PATTERN[0]*PATTERN[1],3),np.float32)
    p[:,:2]=np.mgrid[0:PATTERN[0],0:PATTERN[1]].T.reshape(-1,2)*SQUARE
    return p

def detect(image):
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY) if image.ndim==3 else image
    if gray.shape[::-1]!=SIZE: raise ValueError('unexpected image dimensions')
    ok,p=cv2.findChessboardCorners(gray,PATTERN,cv2.CALIB_CB_ADAPTIVE_THRESH|cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_FAST_CHECK)
    if not ok: return None
    return cv2.cornerSubPix(gray,p,(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,40,.001))

def fit(train,test):
    if len(train)<15 or len(test)<5: raise ValueError('need >=15 training and >=5 independent holdout views')
    obj=object_points()
    rms,K,D,_,_=cv2.calibrateCamera([obj]*len(train),train,SIZE,None,None,flags=cv2.CALIB_FIX_K3)
    errors=[]
    for image in test:
        ok,r,t=cv2.solvePnP(obj,image,K,D)
        if not ok: raise RuntimeError('holdout pose solve failed')
        proj,_=cv2.projectPoints(obj,r,t,K,D)
        errors.extend(np.linalg.norm((proj-image).reshape(-1,2),axis=1).tolist())
    allp=np.concatenate(train).reshape(-1,2)
    coverage=(allp.max(0)-allp.min(0))/np.array(SIZE)
    return {'width':SIZE[0],'height':SIZE[1],'distortion_model':'plumb_bob','K':K.tolist(),'D':D.ravel().tolist(),'train_views':len(train),'holdout_views':len(test),'train_rms_px':float(rms),'holdout_rms_px':float(np.sqrt(np.mean(np.square(errors)))),'holdout_p95_px':float(np.percentile(errors,95)),'coverage_xy':coverage.tolist()}

def from_directory(directory):
    directory=Path(directory)
    groups=[]
    for split in ('train','holdout'):
        corners=[]; rejected=[]
        for p in sorted((directory/split).glob('*.png')):
            im=cv2.imread(str(p),cv2.IMREAD_GRAYSCALE)
            if im is None: raise ValueError(str(p))
            c=detect(im)
            if c is None: rejected.append(p.name)
            else: corners.append(c)
        print(split,'accepted',len(corners),'rejected',rejected)
        groups.append(corners)
    return fit(*groups)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('output');a=p.parse_args()
    report=from_directory(a.directory);report['source']='user_supplied_images_unverified_origin'
    Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
