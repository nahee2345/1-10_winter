#!/usr/bin/env python3
"""Actual Gazebo diagnostic. Empty snapshots remain UNKNOWN without producer attestation."""
import json, os, re, subprocess, time
from pathlib import Path
import xml.etree.ElementTree as E
root=Path("results/contact_transition").resolve()
root.mkdir(parents=True,exist_ok=True)
(root/"results").mkdir(exist_ok=True)
world=root/"trial.sdf"
world.write_text("""<sdf version="1.9"><world name="contact_trial">
<gravity>0 0 -9.8</gravity><physics name="test" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
<plugin filename="/tmp/libcontact_audit.so" name="winter::ContactAudit"/>
<model name="ground"><static>true</static><link name="floor"><collision name="floor_collision"><pose>0 0 -.05 0 0 0</pose><geometry><box><size>2 2 .1</size></box></geometry></collision></link></model>
<model name="probe"><pose>0 0 .2 0 0 0</pose><link name="body"><inertial><mass>.1</mass><inertia><ixx>.000016</ixx><iyy>.000016</iyy><izz>.000016</izz></inertia></inertial><collision name="sphere"><geometry><sphere><radius>.02</radius></sphere></geometry></collision><sensor name="touch" type="contact"><always_on>true</always_on><update_rate>1000</update_rate><contact><collision>sphere</collision></contact></sensor></link></model>
</world></sdf>""")
env=dict(os.environ,GZ_PARTITION="transition_"+str(os.getpid()))
def cmd(args,timeout=10):
    return subprocess.run(["gz",*args],env=env,cwd=root,text=True,capture_output=True,timeout=timeout)
def service(s,reqtype,request):
    p=cmd(["service","-s","/world/contact_trial/"+s,"--reqtype",reqtype,"--reptype","gz.msgs.Boolean","--timeout","5000","--req",request])
    with (root/"commands.log").open("a") as f:f.write(str((s,request,p.returncode,p.stdout,p.stderr))+"\n")
    if p.returncode or not re.search(r"data:\s*true",p.stdout):raise RuntimeError("service failed: "+s)
audit=root/"results/ecs_contacts.log"
def rows():
    if not audit.exists():return []
    result=[]
    for line in audit.open():
        m=re.fullmatch(r'STEP (\d+) (\d+) (\d+) (\d+) "sphere" (?:ECS_SNAPSHOT (\d+)|MISSING_COMPONENT)\n',line)
        if m:result.append((int(m[1]),int(m[2]),int(m[3]),None if m[5] is None else int(m[5])))
    return result
def wait_for(predicate):
    for _ in range(100):
        if predicate():return
        if server.poll() is not None:raise RuntimeError("server exited")
        time.sleep(.1)
    raise RuntimeError("step evidence timeout")
def phase(label,steps,expected):
    before=rows();last=before[-1][0] if before else 0
    service("control","gz.msgs.WorldControl","pause: true multi_step: "+str(steps))
    # Audit flushes each 100 iterations. Each phase has 100-step alignment.
    wait_for(lambda: bool(rows()) and rows()[-1][0]>=last+steps)
    after=[r for r in rows() if r[0]>last]
    tail=after[-50:]
    observed="UNKNOWN" if len(tail)!=50 or any(r[3] is None for r in tail) else "CONTACT" if all(r[3]>0 for r in tail) else "EMPTY_SNAPSHOT" if all(r[3]==0 for r in tail) else "MIXED"
    status="PASS" if expected=="CONTACT" and observed=="CONTACT" else "BLOCKED" if expected=="NO_CONTACT" and observed=="EMPTY_SNAPSHOT" else "FAIL"
    result.append(dict(phase=label,expected=expected,observed=observed,status=status,first=after[0],last=after[-1],samples=len(after)))
def lift():
    service("set_pose","gz.msgs.Pose",'name: "probe" position { z: 0.2 } orientation { w: 1 }')
result=[]
with (root/"server.log").open("w") as log:
    server=subprocess.Popen(["gz","sim","-v","4","-s","--physics-engine","gz-physics-dartsim-plugin",str(world)],cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT)
    try:
        wait_for(lambda:"/world/contact_trial/control" in cmd(["service","-l"]).stdout)
        phase("airborne",100,"NO_CONTACT")
        phase("fall_and_settle",1000,"CONTACT")
        before=rows()[-1]
        time.sleep(.5)
        after=rows()[-1]
        result.append(dict(phase="paused",expected="no new step",observed=[before,after],status="PASS" if before==after else "FAIL"))
        lift()
        phase("release",100,"NO_CONTACT")
        phase("recontact",1000,"CONTACT")
        # Deliberately absent evidence is an UNKNOWN, not a zero-force sample.
        result.append(dict(phase="missing_evidence",expected="UNKNOWN",observed="UNKNOWN",status="BLOCKED",note="actual producer interruption not yet tested"))
    except Exception as exc:
        result.append(dict(phase="execution",status="FAIL",error=repr(exc)))
    finally:
        server.terminate()
        try:server.wait(timeout=10)
        except subprocess.TimeoutExpired:server.kill();server.wait()
(root/"trial_results.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
raise SystemExit(any(r["status"]!="PASS" for r in result))
