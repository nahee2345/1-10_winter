#!/usr/bin/env python3
import hashlib,json,os,tarfile
from pathlib import Path
out=Path('evidence');out.mkdir(exist_ok=True)
groups={k:[] for k in ('physics','model','render','diagnostics')}
for root in ('models','worlds','results'):
    for p in sorted(Path(root).rglob('*')):
        if not p.is_file():continue
        group='model' if root!='results' else ('physics' if p.is_relative_to('results/topics') else 'render' if p.is_relative_to('results/render') else 'diagnostics')
        groups[group].append(p)
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
inventory={'commit':os.getenv('GITHUB_SHA'),'run_id':os.getenv('GITHUB_RUN_ID'),'groups':{}}
hashes=[]
for group,paths in groups.items():
    archive=out/(group+'.tar.gz')
    with tarfile.open(archive,'w:gz') as t:
        for p in paths:t.add(p,arcname=str(p),recursive=False)
    inventory['groups'][group]={'archive':archive.name,'sha256':digest(archive),'files':[{'path':str(p),'bytes':p.stat().st_size,'sha256':digest(p)} for p in paths]}
    hashes.append(f'{digest(archive)}  {archive.name}')
(out/'inventory.json').write_text(json.dumps(inventory,indent=2))
(out/'SHA256SUMS').write_text('\n'.join(hashes)+'\n')
