import csv,json,tempfile,unittest
from pathlib import Path
from camera_monitor_track import TrackReader,tail_rows

class TrackTests(unittest.TestCase):
    def test_switch_and_partial_log(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);active=root/'active';reader=TrackReader(active,root)
            self.assertEqual(reader.snapshot()['status'],'WAITING')
            for name in ('trial1','trial2'):
                p=root/name;p.mkdir();active.write_text(str(p))
                (p/'monitor_status').write_text('STARTING')
                self.assertFalse(reader.snapshot()['map_ready'])
                (p/'variable_reference.csv').write_text('x,y,right_inner,left_inner,right_x,right_y,mid_x,mid_y,left_x,left_y\n0,0,-.5,.5,0,-.2,0,0,0,.2\n1,0,-.5,.5,1,-.2,1,0,1,.2\n1,1,-.5,.5,1,.8,1,1,1,1.2\n')
                (p/'mount.json').write_text('{}')
                (p/'poses.csv').write_text('arrival_ns,stamp_ns,x,y,z,qx,qy,qz,qw\n1,1000000000,0,0,0,0,0,0,1\n2,2000000000,1,0,0,0,0,0,1\n3,')
                (p/'traffic_truth.csv').write_text('sim_s,name,station_m,x,y,yaw_rad,speed_mps,center_station_m\n'+''.join(f'2,traffic_{i},1,{i},1,0,1,1\n' for i in range(1,11))+'3,traffic_1,')
                snap=reader.snapshot()
                self.assertEqual(snap['run'],name);self.assertEqual(len(snap['vehicles']),11)
                self.assertEqual(snap['vehicles'][-1]['speed_kmh'],3.6)
                self.assertIn('map',snap);self.assertNotIn('map',reader.snapshot(name))
            active.write_text('/etc');self.assertEqual(reader.snapshot()['status'],'WAITING')
    def test_truncated_tail(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'log';p.write_text('x,y\n'+'12345,2\n'*100+'partial')
            self.assertTrue(tail_rows(p,60))
            self.assertTrue(all(r['y']=='2' for r in tail_rows(p,60)))
if __name__=='__main__':unittest.main()
