#!/usr/bin/env python3
"""Actual Gazebo diagnostic. Empty snapshots remain UNKNOWN without producer attestation."""
import json, os, re, subprocess, time, math, statistics
from pathlib import Path
import xml.etree.ElementTree as E
instrumented=os.environ.get("WINTER_PHYSICS_LIBRARY")
root=Path(os.environ.get("WINTER_TRIAL_ROOT","results/contact_transition")).resolve()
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
direct=root/"physics_steps.log"
if instrumented:
    tree=E.parse(world)
    physics=tree.getroot().find("world/plugin")
    physics.set("filename",str(Path(instrumented).resolve()))
    tree.write(world,encoding="unicode")
    env.update(WINTER_PHYSICS_AUDIT=str(direct),WINTER_RUN_ID=env["GZ_PARTITION"])
def producer():
    records={}
    if not direct.exists():return records
    active=None
    for line in direct.read_text().splitlines():
        parts=line.split()
        if parts and parts[0]=="STEP":
            if len(parts)!=14 or parts[1]!=env["WINTER_RUN_ID"]:raise ValueError("producer identity")
            active=(int(parts[2]),int(parts[3]),parts[4:],[])
        elif parts and parts[0]=="POINT" and active:active[3].append(parts[1:])
        elif line=="END_STEP" and active:
            if active[0] in records:raise ValueError("duplicate producer step")
            records[active[0]]=active;active=None
    return records
def classify(r):
    if not r:return "UNKNOWN"
    _,ns,v,points=r
    world,worlds,stepped,supported,acquired,completed,raw,mapped,processed,status=v
    if status!="COMPLETE" or worlds!="1" or world!=stepped or (supported,acquired,completed)!=("1","1","1") or raw!=mapped or int(raw)!=len(points) or int(processed)<1:return "INVALID"
    try:
        ids={x["id"] for x in json.loads((root/"results/collision_identity.json").read_text())}
        seen=set()
        for q in points:
            if len(q)!=12:return "INVALID"
            a,b=map(int,q[:2]);v=list(map(float,q[2:]))
            if a==b or not {a,b}.issubset(ids) or not all(map(math.isfinite,v)) or abs(math.hypot(*v[3:6])-1)>.02:return "INVALID"
            key=(min(a,b),max(a,b),*v[:3])
            if key in seen:return "INVALID"
            seen.add(key)
    except (ValueError,OSError,KeyError):return "INVALID"
    return "CONTACT" if points else "NO_CONTACT"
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
    if len(after)!=steps or any(b[0]-a[0]!=1 or b[1]-a[1]!=1000000 or b[2]!=a[2] for a,b in zip(after,after[1:])):raise RuntimeError("ECM sample discontinuity")
    motion={int(x.split()[0]):list(map(float,x.split()[1:])) for x in (root/"results/probe_motion.tsv").read_text().splitlines()}
    if any(r[0] not in motion or motion[r[0]][0]!=r[1] or not all(map(math.isfinite,motion[r[0]])) for r in after):raise RuntimeError("missing or invalid motion")
    tail=after[-50:]
    observed="UNKNOWN" if len(tail)!=50 or any(r[3] is None for r in tail) else "CONTACT" if all(r[3]>0 for r in tail) else "EMPTY_SNAPSHOT" if all(r[3]==0 for r in tail) else "MIXED"
    status="PASS" if expected=="CONTACT" and observed=="CONTACT" else "BLOCKED" if expected=="NO_CONTACT" and observed=="EMPTY_SNAPSHOT" else "FAIL"
    if instrumented:
        wait_for(lambda: last+steps in producer())
        records=producer()
        states=[classify(records.get(r[0])) if records.get(r[0]) and records[r[0]][1]==r[1] else "UNKNOWN" for r in after]
        if any(x in ("UNKNOWN","INVALID") for x in states):status="FAIL"
        else:
            observed=states[-1]
            status="PASS" if all(x==expected for x in states[-50:]) and all((x=="CONTACT")==bool(r[3]) for x,r in zip(states,after)) else "FAIL"
        ids={x["name"].split("::")[-1]:x["id"] for x in json.loads((root/"results/collision_identity.json").read_text())}
        forces=[]
        for r in tail:
            record=records[r[0]]
            force=0.
            for q in record[3]:
                a,b=map(int,q[:2])
                if {a,b}!={ids["sphere"],ids["floor_collision"]}:raise RuntimeError("unexpected collision pair")
                force+=float(q[10])*(1 if a==ids["sphere"] else -1)
            forces.append(force)
        if expected=="CONTACT" and (not forces or abs(statistics.mean(forces)-.98)>.049):status="FAIL"
        if expected=="NO_CONTACT" and any(motion[r[0]][3]<=.02 for r in tail):status="FAIL"
        if expected=="CONTACT" and any(abs(motion[r[0]][6])>.01 for r in tail):status="FAIL"
        result.append(dict(phase=label+"_force",mean_N=statistics.mean(forces),min_N=min(forces),max_N=max(forces),status=status))
        result.append(dict(phase=label+"_producer",states={x:states.count(x) for x in set(states)},status=status))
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
        if instrumented:
            # Move evidence away while the actual producer retains its open file descriptor.
            lost=root/"physics_steps_interrupted.log"
            direct.rename(lost)
            last=rows()[-1][0]
            service("control","gz.msgs.WorldControl","pause: true multi_step: 100")
            wait_for(lambda:rows()[-1][0]>=last+100)
            observed=classify(producer().get(last+100))
            result.append(dict(phase="missing_evidence",expected="UNKNOWN",observed=observed,status="PASS" if observed=="UNKNOWN" and lost.exists() else "FAIL"))
        else:pass # official comparison is diagnostic, not producer acceptance
    except Exception as exc:
        result.append(dict(phase="execution",status="FAIL",error=repr(exc)))
    finally:
        # Capture actual loaded libraries from server and child processes.
        maps=[]
        descendants={server.pid}
        for _ in range(10):
            for proc in Path("/proc").glob("[0-9]*"):
                try:
                    if int(re.search(r"^PPid:\s*(\d+)",(proc/"status").read_text(),re.M)[1]) in descendants:descendants.add(int(proc.name))
                except (OSError,TypeError,ValueError):pass
        for proc in [Path("/proc")/str(pid) for pid in descendants]:
            try:
                lines=(proc/"maps").read_text().splitlines()
                hits=sorted({x.split()[-1] for x in lines if "physics-system.so" in x or "libwinter-contact-physics.so" in x})
                if hits:maps.append(dict(pid=proc.name,libraries=hits))
            except (OSError,IndexError):pass
        (root/"loaded_libraries.json").write_text(json.dumps(maps,indent=2))
        if instrumented and not any(str(Path(instrumented).resolve()) in x["libraries"] and not any("physics-system.so" in y for y in x["libraries"]) for x in maps):result.append(dict(phase="library_loading",status="FAIL"))
        server.terminate()
        try:server.wait(timeout=10)
        except subprocess.TimeoutExpired:server.kill();server.wait()
(root/"trial_results.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
if instrumented:
    raise SystemExit(any(r["status"]!="PASS" for r in result))
raise SystemExit(any(r["status"]=="FAIL" for r in result))
