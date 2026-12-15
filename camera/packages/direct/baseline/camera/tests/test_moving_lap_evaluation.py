"""Synthetic metric tests only; actual Gazebo evidence is still mandatory."""
import csv,json,math,tempfile
from pathlib import Path
from evaluate_moving_oval import evaluate
def xy(s,r):
    lap=8+2*math.pi*r;q=(s+2)%lap
    if q<=4:return q-2,-r
    q-=4
    if q<=math.pi*r:
        a=q/r-math.pi/2;return 2+r*math.cos(a),r*math.sin(a)
    q-=math.pi*r
    if q<=4:return 2-q,r
    a=(q-4)/r+math.pi/2;return -2+r*math.cos(a),r*math.sin(a)
def run():
    for lane,r in enumerate((.55,1.,1.45),1):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);lap=8+2*math.pi*r;speed=3/3.6
            (root/'mount.json').write_text(json.dumps(dict(lane=lane,lane_radius_m=r)))
            (root/'run_summary.json').write_text(json.dumps(dict(end='TIME_LIMIT',target_speed_kmh=3)))
            n=math.ceil(lap/.02)+20
            rows=[(round(1e9+i*.02/speed*1e9),*xy(i*.02,r)) for i in range(n)]
            def write(data):
                with (root/'poses.csv').open('w') as f:
                    w=csv.writer(f);w.writerow(['stamp_ns','x','y']);w.writerows(data)
                with (root/'perception.csv').open('w') as f:
                    w=csv.writer(f);w.writerow(['stamp_ns']);w.writerows([[data[0][0]],[data[-1][0]]])
            write(rows);p=evaluate(root)
            assert p['status']=='PASS',p
            assert abs(p['first_lap_seconds']-lap/speed)<.001
            assert abs(p['actual_first_lap_mean_kmh']-3)<.001
            write(rows[:10]);assert evaluate(root)['status']=='FAIL'
            write([(t,0,-r) for t,x,y in rows]);assert evaluate(root)['status']=='FAIL'
    print('three-lane metric cases PASS (synthetic only)')
if __name__=='__main__':run()
