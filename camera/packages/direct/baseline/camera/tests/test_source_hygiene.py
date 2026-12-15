"""Enforce camera-only scope and fewer than 300 physical lines per source file."""
import json,re,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
CODE={'.py','.cc','.cpp','.c','.h','.hpp','.sh','.yaml','.yml','.sdf','.xml','.cmake','.launch'}
# Build the forbidden terms without embedding them in maintained source.
FORBIDDEN=re.compile('li'+'dar|라'+'이다',re.I)
def run():
    raw=subprocess.check_output(['git','ls-files','-z','--','camera','.github/workflows'],cwd=ROOT)
    paths=[p for p in raw.decode().split('\0') if p and (p.startswith('camera/') or p.startswith('.github/workflows/camera-'))]
    records=[];violations=[]
    for name in sorted(paths):
        p=ROOT/name
        data=p.read_bytes()
        try:content=data.decode('utf-8')
        except UnicodeDecodeError:
            if p.suffix.lower() in CODE:violations.append(dict(path=name,reason='non_utf8_source'))
            continue
        lines=content.splitlines()
        code=p.suffix.lower() in CODE or p.name=='CMakeLists.txt'
        records.append(dict(path=name,physical_lines=len(lines),source=code))
        if code and len(lines)>=300:violations.append(dict(path=name,reason='source_line_limit',physical_lines=len(lines)))
        if FORBIDDEN.search(name):violations.append(dict(path=name,reason='out_of_scope_filename'))
        for i,line in enumerate(lines,1):
            if FORBIDDEN.search(line):violations.append(dict(path=name,reason='out_of_scope_reference',line=i))
    sources=[x for x in records if x['source']]
    report=dict(sha=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                scope='camera subtree and camera workflows',files=len(records),source_files=len(sources),
                max_source_lines=max((x['physical_lines'] for x in sources),default=0),
                source_line_limit_exclusive=300,violations=violations,files_detail=records)
    print(json.dumps(report,indent=2,ensure_ascii=False))
    return bool(sources) and not violations
if __name__=='__main__':raise SystemExit(0 if run() else 1)
