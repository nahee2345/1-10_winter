"""Run native scheduler on pinned actual map, no Gazebo runtime."""
import csv,importlib.util,subprocess,sys,tempfile
from pathlib import Path
from add_lidar_traffic import routes
def main():
    path=Path(sys.argv[1])
    spec=importlib.util.spec_from_file_location("geometry",path)
    g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
    rows,_,_=g.geometry()
    import math
    with tempfile.TemporaryDirectory() as d:
        out=Path(d)
        with (out/"variable_reference.csv").open("w") as f:
            w=csv.writer(f);w.writerow(("x","y","right_x","right_y","mid_x","mid_y","left_x","left_y"))
            for x,y,t,k,guides in rows:w.writerow((x,y,*(v for a,_ in guides for v in (x-a*math.sin(t),y+a*math.cos(t)))))
        paths=routes(out)
        src=Path(__file__).resolve().parents[1]/"tests/traffic_build/test_scheduler.cc"
        exe=out/"test_scheduler"
        subprocess.run(["g++","-std=c++17","-O2",str(src),"-o",str(exe)],check=True)
        subprocess.run([str(exe),*(str(p[1]) for p in paths)],check=True)
if __name__=="__main__":main()
