import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from transport_fps import input_metrics
from audit import evaluate

class Tests(unittest.TestCase):
    def test_input(self):
        self.assertEqual(input_metrics((1,0,0),(61,1_000_000_000,1_000_000_000))['input_fps_wall'],60.)
        self.assertEqual(input_metrics(None,None)['input_fps_status'],'FAIL')
        self.assertEqual(input_metrics((1,0,0),(61,2_000_000_000,1_000_000_000))['input_fps_status'],'FAIL')
    def test_output(self):
        run=dict(transport='direct',perception_backend='cuda',input_fps_wall=60.,output_fps_wall=50.)
        lap=dict(status='PASS',completed_laps=2)
        self.assertEqual(evaluate(run,lap,'direct')['status'],'PASS')
        self.assertEqual(evaluate(dict(run,output_fps_wall=49.9),lap,'direct')['status'],'FAIL')
        self.assertEqual(evaluate(dict(run,input_fps_wall=59.9),lap,'direct')['status'],'FAIL')
        self.assertEqual(evaluate(dict(run,perception_backend='cpu_ci'),lap,'direct')['status'],'FAIL')
        self.assertEqual(evaluate(dict(run,transport='ros2'),lap,'ros2')['status'],'FAIL')
        self.assertEqual(evaluate(dict(run,transport='ros2'),dict(lap,ros_transport_status='PASS',ros_guard_output_fps_wall=50.),'ros2')['status'],'PASS')
        self.assertEqual(evaluate(run,dict(lap,completed_laps=1),'direct')['status'],'FAIL')
if __name__=='__main__':unittest.main()
