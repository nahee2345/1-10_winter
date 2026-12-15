"""Fail closed on missing evidence, failed lap, or wall-clock FPS."""
import json,sys,math
from pathlib import Path

def meets(value,target):
    return isinstance(value,(float,int)) and math.isfinite(value) and value>=target

def evaluate(run,lap,mode):
    output=lap.get('ros_guard_output_fps_wall') if mode=='ros2' else run.get('output_fps_wall')
    input_fps=run.get('input_fps_wall')
    ok=(run.get('transport')==mode and run.get('perception_backend')=='cuda'
        and not run.get('error') and lap.get('status')=='PASS'
        and meets(lap.get('completed_laps'),2)
        and meets(input_fps,60.) and meets(output,50.)
        and (mode!='ros2' or lap.get('ros_transport_status')=='PASS'))
    return dict(status='PASS' if ok else 'FAIL',input_fps_wall=input_fps,
                input_fps_sim=run.get('input_fps_sim'),output_fps_wall=output,
                input_target_fps=60,output_target_fps=50,
                lap_status=lap.get('status'),completed_laps=lap.get('completed_laps'),
                transport=run.get('transport'),backend=run.get('perception_backend'),
                ros_transport_status=lap.get('ros_transport_status'),
                termination=run.get('end'),error=run.get('error'))

def main(root,mode,maps):
    results=[]
    for lighting in maps:
        paths=list(root.glob(f'track100m_{lighting}_*/lane_1'))
        try:
            if len(paths)!=1:raise ValueError('missing or ambiguous run directory')
            p=paths[0]
            if (p/'controller_exit.txt').read_text().strip()!='0':raise ValueError('controller failed')
            r=evaluate(json.loads((p/'run_summary.json').read_text()),
                       json.loads((p/'lap_evaluation.json').read_text()),mode)
        except (OSError,ValueError,KeyError,TypeError) as e:
            r=dict(status='BLOCKED',error=str(e))
        results.append(dict(lighting=lighting,**r))
    result=dict(mode=mode,status='PASS' if results and all(r['status']=='PASS' for r in results) else 'FAIL',results=results)
    (root/'transport_60in50out.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
    return 0 if result['status']=='PASS' else 1

if __name__=='__main__':
    sys.exit(main(Path(sys.argv[1]),sys.argv[2],sys.argv[3:]))
