import sys,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from random_track_fixture import build,generate
import numpy as np
def run():
    for seed in range(30):
        g=build(seed);assert np.allclose(g["center"][0],g["center"][-1])
        assert min(g["min_sampled_radius_m"])>=.5
        counts=1+g["active"][1].astype(int)+g["active"][2].astype(int)
        assert set(counts)=={1,2,3}
        assert np.array_equal(g["center"],build(seed)["center"])
    with tempfile.TemporaryDirectory() as d:
        g=generate(0,d,"shadow",14,False,.4)
        assert (Path(d)/"world.sdf").exists()
        assert (Path(d)/"evaluation_truth.json").exists()
        assert g["actual_obstacles"]<=14
if __name__=="__main__":run()
