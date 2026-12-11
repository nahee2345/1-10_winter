"""Experimental torque controller; compliant center shaft approximation."""
import subprocess, re, time, math
from motor_reference import Motor
from drivetrain_reference import Drivetrain
names=[f'{a}_{s}_spin' for a in ('front','rear') for s in ('left','right')]
def publish(n,value):
    subprocess.run(['gz','topic','-t',f'/model/tt02_bumperless/joint/{n}/cmd_force','-m','gz.msgs.Double','-p',f'data: {value}'],check=True,timeout=5)
def speeds():
    raw=None
    for attempt in range(3):
        try:
            raw=subprocess.check_output(['gz','topic','-e','-n','1','-t','/hardware/encoders'],text=True,timeout=5)
            break
        except subprocess.TimeoutExpired:
            print(f'Encoder reception timeout {attempt+1}/3',flush=True)
            for n in names:publish(n,0.)
    if raw is None:raise RuntimeError('No encoder sample after three attempts')
    out={}
    for n in names:
        match=re.search(r'name: "(?:[^"]*::)?'+n+r'"([\s\S]*?)(?=\n  name:|\Z)',raw)
        if not match: raise RuntimeError('missing encoder '+n)
        v=re.search(r'\bvelocity:\s*([-+\deE.]+)',match[1])
        if not v: raise RuntimeError('missing velocity '+n)
        out[n]=float(v[1])
        if not math.isfinite(out[n]) or abs(out[n])>250:
            raise RuntimeError(f'Nonphysical wheel velocity {n}: {out[n]} rad/s')
    return [out[n] for n in names]
def run(duty=.35,duration=8):
    m=Motor();d=Drivetrain()
    for n in names:
        topic=f'/model/tt02_bumperless/joint/{n}/cmd_force'
        print(subprocess.check_output(['gz','topic','-i','-t',topic],text=True,timeout=5),flush=True)
    end=time.monotonic()+duration
    try:
        while time.monotonic()<end:
            v=speeds()
            _,torque=m.evaluate(duty,sum(v)/4*d.ratio)
            f,r=d.evaluate(sum(v)/4*d.ratio,torque,(v[1]-v[0])/2,(v[3]-v[2])/2)
            front=(v[0]+v[1])/2
            rear=(v[2]+v[3])/2
            # Equal and opposite axle coupling; permits left/right differentiation.
            coupling=max(-.15,min(.15,.02*(front-rear)))
            torques=[f[2]-coupling/2,f[3]-coupling/2,r[2]+coupling/2,r[3]+coupling/2]
            print('wheel_speed_rad_s',v,'command_torque_Nm',torques,flush=True)
            for n,x in zip(names,torques):publish(n,x)
    finally:
        for n in names:publish(n,0.)
if __name__=='__main__':run()
