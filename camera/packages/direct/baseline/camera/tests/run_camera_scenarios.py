"""Camera-only rendered track coverage. No truth used by perception."""
import json,sys,subprocess
from pathlib import Path
CASES=[
    dict(name='normal',seed=0,station=.12,lighting='normal',obstacles=0,polarity='bright',reverse=False),
    dict(name='dim',seed=1,station=.28,lighting='dark',obstacles=0,polarity='bright',reverse=False),
    dict(name='bright',seed=2,station=.52,lighting='bright',obstacles=0,polarity='bright',reverse=False),
    dict(name='shadow_occlusion',seed=3,station=.40,lighting='shadow',obstacles=14,polarity='bright',reverse=False),
    dict(name='white_floor',seed=4,station=.70,lighting='normal',obstacles=0,polarity='dark',reverse=False),
    dict(name='opposite_view',seed=5,station=.85,lighting='normal',obstacles=0,polarity='bright',reverse=True)]
def run(root):
    root.mkdir(parents=True,exist_ok=True);results=[]
    for case in CASES:
        d=root/case['name'];d.mkdir(exist_ok=True)
        gen=d/'generated';cap=d/'captured'
        args=[sys.executable,'camera/scripts/random_track_fixture.py','--out',str(gen)]
        for k in ('seed','station','lighting','obstacles','polarity'):args.extend(['--'+k,str(case[k])])
        if case['reverse']:args.append('--reverse')
        a=subprocess.run(args,check=False).returncode;b=None;c=None
        if a==0:
            b=subprocess.run(['bash','camera/tests/run_gazebo_case.sh',str(cap),str(gen/'world.sdf'),'--polarity',case['polarity']],check=False).returncode
        if b==0:
            c=subprocess.run([sys.executable,'camera/tests/evaluate_rendered_geometry.py',str(cap),str(gen/'evaluation_truth.json')],check=False).returncode
        results.append(dict(case=case,generation=a,capture_and_replay=b,evaluation=c))
        (root/'results.json').write_text(json.dumps(results,indent=2))
        print(json.dumps(results[-1]),flush=True)
    return all(x['generation']==x['capture_and_replay']==x['evaluation']==0 for x in results)
if __name__=='__main__':raise SystemExit(0 if run(Path(sys.argv[1])) else 1)
