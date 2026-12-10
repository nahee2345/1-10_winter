"""Experimental torque controller; not a mechanically constrained differential."""
import subprocess, re, time, math
from motor_reference import Motor
from drivetrain_reference import Drivetrain
names=[f'{a}_{s}_spin' for a in ('front','rear') for s in ('left','right')]
def publish(n,value):
    subprocess.run(['gz','topic','-t',f'/model/tt02_bumperless/joint/{n}/cmd_force','-m','gz.msgs.Double','-p',f'data: {value}'],check=True,timeout=5)
def speeds():
    raw=subprocess.check_output(['gz','topic','-e','-n','1','-t','/hardware/encoders'],text=True,timeout=10)
    out={}
    for n in names:
        match=re.search(r'name: "(?:[^"]*::)?'+n+r'"([\s\S]*?)(?=\n  name:|\Z)',raw)
        if not match: raise RuntimeError('missing encoder '+n)
        v=re.search(r'\bvelocity:\s*([-+\deE.]+)',match[1])
        out[n]=float(v[1]) if v else 0.
    return [out[n] for n in names]
def run(duty=.15,duration=5):
    m=Motor();d=Drivetrain();end=time.monotonic()+duration
    try:
        while time.monotonic()<end:
            v=speeds()
            _,torque=m.evaluate(duty,sum(v)/4*d.ratio)
            f,r=d.evaluate(sum(v)/4*d.ratio,torque,(v[1]-v[0])/2,(v[3]-v[2])/2)
            for n,x in zip(names,f[2:]+r[2:]):publish(n,x)
    finally:
        for n in names:publish(n,0.)
if __name__=='__main__':run()
