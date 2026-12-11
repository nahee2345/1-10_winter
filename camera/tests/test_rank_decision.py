"""Rank bracket proof tests and optional hardware full-output comparison."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from cuda_rank_decision import rank_status
from stripe_detector import thickness_pixels,component_labels
from component_joint import finish_joint
from test_joint_components import compare_joint
from test_scale_parallel_equivalence import equal

def test_bracket():
    rng=np.random.default_rng(53);count=0
    for n in range(1,101):
        x=rng.integers(1,40,n)
        for t in range(1,41):
            result=rank_status(n,int((x<=t-.01).sum()),int((x<=t+.01).sum()))
            if result is not None:assert result==bool(np.percentile(x,90)<=t)
            count+=1
    return count

def compare_rank(owner):
    rng=np.random.default_rng(53);count=0
    for res in (.0025,.005):
        for w in (.03,.05):
            masks=[np.ones((n,2*n+1),np.uint8) for n in range(1,65)]
            for a in masks[::3]:a[a.shape[0]//2,a.shape[1]//2]=0
            masks[0][:]=1
            for _ in range(12):
                a=(rng.random((45,73))>.1).astype(np.uint8);masks.append(a)
            widths=[w]*len(masks)
            old=owner.batch.mixed(masks,[w*2.1/(2*res)]*len(masks))
            expected=[2*v*res<=w*2.1 for v in old]
            actual=owner.decision(masks,widths,res)
            assert actual==expected
            assert actual==[2*thickness_pixels(a)*res<=w*2.1 for a in masks]
            count+=len(masks)
    return count

if __name__=='__main__':print('rank bracket cases',test_bracket())
