"""Read-only top-down viewer from simulator evaluation logs, never control inputs."""
import csv,math,threading
from pathlib import Path

def tail_rows(path,limit=65536):
    try:
        with path.open('rb') as f:
            header=f.readline().decode().strip().split(',')
            begin=f.tell();f.seek(0,2);end=f.tell()
            start=max(begin,end-limit);f.seek(start);raw=f.read()
        lines=raw.split(b'\n')
        if start>begin:lines=lines[1:]
        if lines:lines=lines[:-1]  # only complete newline-terminated rows
        return [dict(zip(header,row)) for line in lines if line
                for row in csv.reader([line.decode(errors='replace')]) if len(row)==len(header)]
    except (OSError,UnicodeError,csv.Error):return []

def number(v):
    x=float(v)
    if not math.isfinite(x):raise ValueError('nonfinite')
    return round(x,4)

def reference(path):
    variable=path/'variable_reference.csv'
    road=variable if variable.is_file() else path/'road_center_reference.csv'
    if not road.is_file():road=path/'lane_reference.csv'
    try:
        with road.open() as f:rows=list(csv.DictReader(f))
        if len(rows)<3:return None
        stride=max(1,len(rows)//1000)
        lines={}
        if variable.is_file():
            for name in ('right','mid','left'):
                lines[name]=[[number(r[name+'_x']),number(r[name+'_y'])] for r in rows[::stride]]
            for name,col in (('boundary_right','right_inner'),('boundary_left','left_inner')):
                pts=[]
                for i in range(0,len(rows),stride):
                    r=rows[i];a=rows[(i-1)%len(rows)];b=rows[(i+1)%len(rows)]
                    dx=float(b['x'])-float(a['x']);dy=float(b['y'])-float(a['y']);n=math.hypot(dx,dy)
                    d=float(r[col]);x=float(r['x']);y=float(r['y'])
                    if n>1e-9:pts.append([number(x-d*dy/n),number(y+d*dx/n)])
                lines[name]=pts
        else:
            lines['center']=[[number(r['x']),number(r['y'])] for r in rows[::stride]]
        return lines
    except (OSError,ValueError,KeyError,TypeError,csv.Error):return None

class TrackReader:
    def __init__(self,active,root):
        self.active=Path(active) if active else None
        self.root=Path(root).resolve();self.run=None;self.map=None;self.lock=threading.Lock()
    def snapshot(self,known=''):
        if self.active is None:return dict(status='WAITING',vehicles=[])
        try:
            path=Path(self.active.read_text().strip()).resolve()
            if not path.is_relative_to(self.root):return dict(status='WAITING',vehicles=[])
            run=str(path.relative_to(self.root))
        except (OSError,ValueError):return dict(status='WAITING',vehicles=[])
        with self.lock:
            if run!=self.run:self.run=run;self.map=None
            if self.map is None and (path/'mount.json').is_file():self.map=reference(path)
            track_map=self.map
        try:status=(path/'monitor_status').read_text().strip()
        except OSError:status='STARTING'
        vehicles={}
        for r in tail_rows(path/'traffic_truth.csv'):
            try:
                name=r['name'];vehicles[name]=dict(name=name,x=number(r['x']),y=number(r['y']),
                    yaw=number(r['yaw_rad']),speed_kmh=number(float(r['speed_mps'])*3.6),sim_s=number(r['sim_s']))
            except (ValueError,KeyError,TypeError):continue
        for r in tail_rows(path/'traffic_truth.csv.overtake.csv'):
            try:
                if r['name'] in vehicles:
                    vehicles[r['name']]['maneuver']='RETURN' if r['changing']=='1' and r['returning']=='1' else 'CHANGE' if r['changing']=='1' else 'FOLLOW'
            except KeyError:continue
        poses=tail_rows(path/'poses.csv',16384)
        if poses:
            try:
                r=poses[-1];qx,qy,qz,qw=(float(r[k]) for k in ('qx','qy','qz','qw'))
                yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
                speed=None
                if len(poses)>1:
                    a=poses[-2];dt=(int(r['stamp_ns'])-int(a['stamp_ns']))/1e9
                    if dt>0:speed=number(3.6*math.hypot(float(r['x'])-float(a['x']),float(r['y'])-float(a['y']))/dt)
                vehicles['ego']=dict(name='ego',x=number(r['x']),y=number(r['y']),yaw=number(yaw),speed_kmh=speed,sim_s=number(int(r['stamp_ns'])/1e9))
            except (ValueError,KeyError,TypeError):pass
        result=dict(run=run,status=status,vehicles=list(vehicles.values()),map_ready=track_map is not None)
        if track_map is not None and known!=run:result['map']=track_map
        return result
