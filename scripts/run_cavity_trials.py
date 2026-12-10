#!/usr/bin/env python3
import json, os, re, subprocess, tempfile
from pathlib import Path
import xml.etree.ElementTree as E
root=Path("results/cavity").resolve()
results=[]
for case in json.loads((root/"manifest.json").read_text()):
    dest=root/case["case"];dest.mkdir(exist_ok=True)
    (dest/"results").mkdir(exist_ok=True)
    tree=E.parse(case["world"])
    E.SubElement(tree.getroot().find("world"),"plugin",filename="/tmp/libcontact_audit.so",name="winter::ContactAudit")
    world=dest/"trial.sdf";tree.write(world,encoding="utf-8",xml_declaration=True)
    env=dict(os.environ,GZ_PARTITION="cavity_"+case["case"]+"_"+str(os.getpid()))
    rc=None
    try:
        with (dest/"server.log").open("w") as log:
            rc=subprocess.run(["gz","sim","-v","4","-s","-r","--iterations","500","--physics-engine","gz-physics-dartsim-plugin",str(world)],cwd=dest,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=45).returncode
    except subprocess.TimeoutExpired:pass
    audit=dest/"results/ecs_contacts.log"
    rows=[]
    if audit.exists():
        for line in audit.open():
            m=re.fullmatch(r'STEP (\d+) (\d+) (\d+) (\d+) "sphere" ECS_SNAPSHOT (\d+)\n',line)
            if m:rows.append(tuple(map(int,m.groups())))
    valid=rc==0 and len(rows)>=100 and rows[-1][1]-rows[0][1]>=100000000 and len({r[2] for r in rows})==1
    observed=any(r[4]>0 for r in rows)
    # Positive detection is observed; negative needs certified freshness / release control.
    status="BLOCKED"
    if valid and observed:status="PASS" if case["expected_contact"] else "FAIL"
    if valid and not observed and case["expected_contact"]:status="FAIL"
    results.append(dict(case,returncode=rc,probe_snapshots=len(rows),observed_contact=observed,status=status))
(root/"trial_results.json").write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
raise SystemExit(any(r["status"]!="PASS" for r in results))
