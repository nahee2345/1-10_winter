#!/usr/bin/env python3
"""Prototype only: all dimensions except L, D, W and steering input are assumptions."""
from pathlib import Path
import xml.etree.ElementTree as E
import math
ROOT=Path(__file__).resolve().parents[1]
L,D,W=0.257,0.067,0.027
TRACK=0.162 # provisional, not inferred from body width
EQUIVALENT_LIMIT=math.radians(28)
R_MIN=L/math.tan(EQUIVALENT_LIMIT)
INNER_LIMIT=math.atan(L/(R_MIN-TRACK/2))
OUTER_LIMIT=math.atan(L/(R_MIN+TRACK/2))
# Individual joint limits are simulation candidates, not measured hardware limits.
def ackermann(delta):
    if abs(delta)>EQUIVALENT_LIMIT+1e-12: raise ValueError("equivalent steering limit exceeded")
    if abs(delta)<1e-12: return 0.,0.
    r=L/math.tan(abs(delta))
    inner=math.atan(L/(r-TRACK/2))
    outer=math.atan(L/(r+TRACK/2))
    return (inner,outer) if delta>0 else (-outer,-inner)
# Bare chassis mass budget; positions and dimensions in rear-axle frame, SI.
# Fixed parts are aggregated into base_link using parallel axis theorem.
PARTS=[
('tub',.350,(.1285,0,-.006),(.292,.120,.034)),
('drivetrain',.220,(.1285,0,.008),(.285,.055,.040)),
('suspension_fixed_dampers',.030,(.1285,0,.005),(.257,.120,.045)),
('motor',.180,(.045,-.034,.015),(.050,.036,.036)),
('servo',.060,(.195,-.025,.014),(.035,.020,.036)),
]
# Existing mass proxies; C1 allocation replaced after argument parsing.
PAYLOAD=[
('battery',.450,(.135,.035,.025),(.135,.042,.035)),
('jetson',.450,(.145,-.025,.075),(.100,.080,.045)),
('lidar',.200,(.145,0,.090),(.070,.070,.050)),
('camera',.050,(.1285,0,.2665),(.035,.035,.025)),
('power',.230,(.185,.020,.055),(.070,.050,.035)),
('mount',.300,(.1285,0,.135),(.110,.100,.230)),
('wiring_imu_encoder_switches',.180,(.120,0,.045),(.150,.100,.035)),
]
import argparse,json
parser=argparse.ArgumentParser()
parser.add_argument('--mass',choices=['bare','3kg'],default='3kg')
parser.add_argument('--collision',choices=['compound16','compound24','compound32','solid','quad','triangle'],default='compound24')
parser.add_argument('--lidar-scan-height-mm',type=float,default=104.8)
parser.add_argument('--lidar-realistic-source',action='store_true',help='100Hz, 1000-ray internal snapshots for rolling C1 adapter; not delivered C1 frames')
parser.add_argument('--lidar-occluders',action='store_true',help='Display approximate payload outlines for occlusion study only')
args=parser.parse_args()
# Nominal ground = tire contact, not initial 2 mm spawn gap.
C1_X=.225
C1_BASE=args.lidar_scan_height_mm/1000-.0298-D/2
C1_SCAN=C1_BASE+.0298
if not math.isfinite(C1_BASE) or not 100<=args.lidar_scan_height_mm<=120:
    parser.error('This location supports scan heights 100..120 mm only; lower heights need a different bracket')
# 110 g datasheet sensor, 40 g estimated bracket, 50 g installation
# reserve replace previous 200 g placeholder, preserving 3 kg.
PAYLOAD=[p for p in PAYLOAD if p[0]!='lidar']+[
    ('c1_sensor',.110,(C1_X,0,C1_BASE+.02065),(.0556,.0556,.0413)),
    ('c1_bracket_estimate',.040,(C1_X,0,(.025+C1_BASE)/2),(.064,.120,C1_BASE-.025)),
    ('c1_installation_reserve',.050,(C1_X,0,C1_BASE-.003),(.064,.064,.003)),
]
def aggregate(l,parts):
    total=sum(p[1] for p in parts)
    center=[sum(p[1]*p[2][j] for p in parts)/total for j in range(3)]
    inertia=[0.]*6
    for _,mass,xyz,size in parts:
        x,y,z=[xyz[j]-center[j] for j in range(3)]
        a,b,c=size
        terms=[mass*((b*b+c*c)/12+y*y+z*z),mass*((a*a+c*c)/12+x*x+z*z),mass*((a*a+b*b)/12+x*x+y*y),-mass*x*y,-mass*x*z,-mass*y*z]
        inertia=[u+v for u,v in zip(inertia,terms)]
    i=l.find('inertial');i.clear();pose(i,*center);add(i,'mass',total)
    a=add(i,'inertia')
    for key,value in zip(('ixx','iyy','izz','ixy','ixz','iyz'),inertia):add(a,key,value)
    return total,center

def add(p,t,v=None,**attrs):
    e=E.SubElement(p,t,attrs)
    if v is not None: e.text=str(v)
    return e
def pose(p,x,y,z,r=0,pitch=0,yaw=0):
    add(p,'pose',f'{x} {y} {z} {r} {pitch} {yaw}')
def link(m,n,x,y,z,mass,dx,dy,dz):
    l=add(m,'link',name=n); pose(l,x,y,z)
    i=add(l,'inertial'); add(i,'mass',mass); a=add(i,'inertia')
    for k,v in [('ixx',mass*(dy*dy+dz*dz)/12),('iyy',mass*(dx*dx+dz*dz)/12),('izz',mass*(dx*dx+dy*dy)/12),('ixy',0),('ixz',0),('iyz',0)]: add(a,k,v)
    return l
def shape(l,n,xyz,size,color,kind='box',collision=True,rotation=(0,0,0)):
    for tag in (['visual','collision'] if collision is True else ['collision'] if collision=='only' else ['visual']):
        a=add(l,tag,name=n+'_'+tag); pose(a,*xyz,*rotation)
        g=add(add(a,'geometry'),kind)
        if kind=='box': add(g,'size',' '.join(map(str,size)))
        else: add(g,'radius',size[0]);add(g,'length',size[1])
        if tag=='visual':
            mat=add(a,'material');add(mat,'ambient',color);add(mat,'diffuse',color)
        elif kind=='cylinder':
            ode=add(add(add(a,'surface'),'friction'),'ode');add(ode,'mu',0.8);add(ode,'mu2',0.8)
def ring_mesh():
    # annular tread with exact outer/inner radii at vertices; axis Y
    path=ROOT/'models/tt02_bumperless/meshes/tire.obj'
    path.parent.mkdir(parents=True,exist_ok=True)
    N=96; lines=['mtllib tire.mtl','usemtl rubber']
    (path.parent/'tire.mtl').write_text('newmtl rubber\nKa 0.07 0.07 0.07\nKd 0.07 0.07 0.07\nKs 0.02 0.02 0.02\n')
    for y,r in [(-W/2,D/2),(W/2,D/2),(-W/2,.022),(W/2,.022)]:
        for i in range(N):
            a=2*math.pi*i/N
            lines.append(f'v {r*math.cos(a)} {y} {r*math.sin(a)}')
    for i in range(N):
        j=(i+1)%N
        for a,b,rev in [(0,1,False),(2,3,True),(0,2,True),(1,3,False)]:
            ids=[a*N+i+1,a*N+j+1,b*N+j+1,b*N+i+1]
            if not rev:ids.reverse()
            lines.append('f '+' '.join(map(str,ids)))
    path.write_text('\n'.join(lines)+'\n')
    return path
mesh=ring_mesh()
# Explicitly triangulated alternative; preserve validated visual asset.
tri=[]
for line in mesh.read_text().splitlines():
    if line.startswith('f '):
        a,b,c,d=line.split()[1:]
        tri.extend([f'f {a} {b} {c}',f'f {a} {c} {d}'])
    else:tri.append(line)
(mesh.parent/'tire_tri.obj').write_text('\n'.join(tri)+'\n')
def tread_collision(w,mode):
    # Native primitive boxes: no triangle mesh passed to ODE in compound mode.
    # Each box is tangent to the inner circle, outer corners lie on outer circle.
    # Conservative cavity, small intersegment overlap; actual rolling ripple needs test.
    if mode.startswith('compound'):
        count=int(mode.removeprefix('compound'))
        half=math.pi/count
        ri=.022
        ro=D/2*math.cos(half)
        tang=D*math.sin(half)
        for j in range(count):
            a=2*math.pi*j/count
            r=(ri+ro)/2
            shape(w,f'tire_segment_{j:02d}',(r*math.cos(a),0,r*math.sin(a)),(ro-ri,W,tang),'0.07 0.07 0.07 1','box','only',(0,-a,0))
            c=w.findall('collision')[-1]
            ode=add(add(add(c,'surface'),'friction'),'ode');add(ode,'mu',.8);add(ode,'mu2',.8)
    elif mode=='solid':
        shape(w,'tire',(0,0,0),(D/2,W),'0.07 0.07 0.07 1','cylinder','only',(math.pi/2,0,0))
    else:
        c=add(w,'collision',name='tire_collision')
        g=add(add(c,'geometry'),'mesh');add(g,'uri','model://tt02_bumperless/meshes/'+('tire_tri.obj' if mode=='triangle' else 'tire.obj'))
        ode=add(add(add(c,'surface'),'friction'),'ode');add(ode,'mu',.8);add(ode,'mu2',.8)

def joint(m,n,parent,child,axis,limits=None):
    j=add(m,'joint',name=n,type='revolute');add(j,'parent',parent);add(j,'child',child)
    a=add(j,'axis');add(a,'xyz',axis)
    if limits:
        lim=add(a,'limit');add(lim,'lower',limits[0]);add(lim,'upper',limits[1])
    return j
s=E.Element('sdf',version='1.9');m=add(s,'model',name='tt02_bumperless')
b=link(m,'base_link',0,0,0,1,0.30,0.13,0.06)
base_mass,base_com=aggregate(b,PARTS+(PAYLOAD if args.mass=='3kg' else []))
# Rear and front wheel wells are formed by a narrow spine and wider central tub.
# Conservative wheel sweep clearance: inner lateral edge >= TRACK/2 - hypot(D/2,W/2).
# Full-width region ends 40 mm before each axle; wheel swept radius <=36.2 mm.
# Model origin at rear axle center; floor is 0.0335 m below it.
# Tub floor and sidewalls, separate gearbox covers, shaft, motor and servo.
shape(b,'tub_floor',(L/2,0,-0.013),(L-.080,.120,.008),'0.12 0.12 0.15 1')
for n,x in [('rear',.01125),('front',L-.01125)]:
    shape(b,n+'_floor',(x,0,-.013),(.0575,.080,.008),'0.12 0.12 0.15 1')
for side in [-1,1]:
    shape(b,'tub_wall_'+str(side),(L/2,side*0.057,0.008),(L-.080,0.006,0.034),'0.15 0.15 0.18 1')
for n,x in [('rear',0),('front',L)]:
    shape(b,n+'_gearbox',(x,0,0.008),(0.057,0.055,0.040),'0.2 0.2 0.22 1')
    for side in [-1,1]:
        shape(b,n+'_damper_'+str(side),(x,side*0.034,0.021),(0.006,0.046),'0.65 0.65 0.65 1','cylinder',True,(side*0.35,0,0))
shape(b,'shaft',(L/2,0,0.008),(0.004,0.205),'0.7 0.7 0.7 1','cylinder',False,(0,math.pi/2,0))
shape(b,'motor',(0.045,-0.034,0.015),(0.018,0.050),'0.55 0.55 0.55 1','cylinder',True,(0,math.pi/2,0))
servo=next(p for p in PARTS if p[0]=='servo')
shape(b,'servo',servo[2],servo[3],'0.15 0.17 0.22 1')
for axle,x in [('rear',0),('front',L)]:
    for side,sign in [('left',1),('right',-1)]:
        n=axle+'_'+side;y=sign*TRACK/2
        # Fixed-pose load-path candidate: arms are a physical link, not a visual
        # bridge. Suspension articulation and closed-loop wishbone motion deferred.
        arm=link(m,n+'_arm_support',x,sign*.037,0,.015,.030,.035,.036)
        for level,z in [('lower',-.012),('upper',.015)]:
            for end in [-1,1]:
                shape(arm,level+'_'+str(end),(end*.009,0,z),(.010,.028,.006),'0.2 0.2 0.2 1')
        shape(arm,'upright_support',(0,sign*.014,0),(.012,.006,.033),'0.35 0.35 0.35 1')
        # Short link to steering pivot; within the open center of the tire.
        shape(arm,'pivot_support',(0,sign*.022,0),(.010,.016,.010),'0.4 0.4 0.4 1')
        fix=add(m,'joint',name=n+'_arm_fixed',type='fixed')
        add(fix,'parent','base_link');add(fix,'child',n+'_arm_support')
        parent=n+'_arm_support'
        if axle=='front':
            # Steering axis remains at wheel center (zero scrub candidate).
            k=link(m,n+'_knuckle',x,y,0,.020,.015,.043,.020)
            shape(k,'bearing_carrier',(0,-sign*.012,0),(.006,.027),'0.4 0.4 0.4 1','cylinder',True,(math.pi/2,0,0))
            shape(k,'inner_pivot',(0,-sign*.024,0),(.010,.010,.019),'0.3 0.3 0.3 1')
            joint(m,n+'_steer',parent,n+'_knuckle','0 0 1',(-INNER_LIMIT,INNER_LIMIT));parent=n+'_knuckle'
        else:
            k=link(m,n+'_upright',x,y,0,.010,.015,.043,.020)
            shape(k,'bearing_carrier',(0,-sign*.012,0),(.006,.027),'0.4 0.4 0.4 1','cylinder',True,(math.pi/2,0,0))
            shape(k,'inner_pivot',(0,-sign*.024,0),(.010,.010,.019),'0.3 0.3 0.3 1')
            fix=add(m,'joint',name=n+'_upright_fixed',type='fixed')
            add(fix,'parent',parent);add(fix,'child',n+'_upright')
            parent=n+'_upright'
        w=link(m,n+'_wheel',x,y,0,0.045,D,W,D)
        # Uniform solid-cylinder approximation, rotation axis Y; not measured tire/rim distribution.
        inertia=w.find('inertial/inertia')
        axial=.5*.045*(D/2)**2
        transverse=.045*(3*(D/2)**2+W**2)/12
        for key,value in [('ixx',transverse),('iyy',axial),('izz',transverse)]: inertia.find(key).text=str(value)
        # Single nonconvex annular collision candidate. DART cavity retention
        # must be independently demonstrated; never infer it from the mesh alone.
        tread_collision(w,args.collision)
        # Visual wheel cavity only: rolling collision retained pending annular physics validation.
        v=add(w,'visual',name='annular_tread');g=add(add(v,'geometry'),'mesh')
        add(g,'uri','model://tt02_bumperless/meshes/tire.obj')
        mat=add(v,'material');add(mat,'ambient','0.07 0.07 0.07 1');add(mat,'diffuse','0.07 0.07 0.07 1');add(mat,'specular','0.02 0.02 0.02 1');add(mat,'emissive','0 0 0 1')
        metal=add(add(mat,'pbr'),'metal');add(metal,'metalness',0);add(metal,'roughness',.95)
        shape(w,'wheel_center',(0,sign*.012,0),(.010,.003),'0.5 0.5 0.5 1','cylinder',True,(math.pi/2,0,0))
        shape(w,'rim',(0,sign*W/2,0),(0.022,0.002),'0.65 0.65 0.65 1','cylinder',False,(math.pi/2,0,0))
        joint(m,n+'_spin',parent,n+'_wheel','0 1 0')
# C1 mount candidate; actual attachment holes and strength unverified.
if args.mass=='3kg':
    dark='0.08 0.09 0.10 1'
    green='0.10 0.42 0.22 1'
    shape(b,'c1_base',(C1_X,0,C1_BASE+.01155),(.0556,.0556,.0231),dark)
    # Simplified optical enclosure: open scan band, no optical physics.
    shape(b,'c1_upper_lower',(C1_X,0,C1_BASE+.0251),(.025,.004),dark,'cylinder')
    shape(b,'c1_upper_cap',(C1_X,0,C1_BASE+.0378),(.025,.007),dark,'cylinder')
    shape(b,'c1_plate',(C1_X,0,C1_BASE-.0015),(.064,.064,.003),green)
    # Rear crossbar spans existing tub walls; front feet on gearbox cover.
    for side in (-1,1):
        # Extend the top plate laterally to the tub wall, above the servo.
        shape(b,'c1_rear_wing_'+str(side),(.205,side*.0455,C1_BASE-.0015),(.012,.029,.003),green)
        for name,x,y,foot,radius in [('rear',.205,side*.057,.025,.003),('front',.250,side*.012,.028,.005)]:
            h=C1_BASE-.003-foot
            assert h>0
            shape(b,'c1_'+name+'_standoff_'+str(side),(x,y,foot+h/2),(radius,h),green,'cylinder')
    if args.lidar_occluders:
        for name,mass,xyz,size in PAYLOAD:
            if name in ('battery','jetson','power','camera'):
                shape(b,'proxy_'+name,xyz,size,'0.35 0.42 0.50 1','box',False)
        shape(b,'proxy_camera_post',(.1285,0,.140),(.010,.010,.230),'0.35 0.42 0.50 1','box',False)
    c1=add(b,'sensor',name='rplidar_c1',type='gpu_lidar')
    pose(c1,C1_X,0,C1_SCAN)
    add(c1,'always_on','true')
    source_n=1000 if args.lidar_realistic_source else 500
    add(c1,'update_rate',100 if args.lidar_realistic_source else 10)
    add(c1,'topic','/lidar/c1/snapshot' if args.lidar_realistic_source else '/lidar/c1/scan')
    add(c1,'visualize','true')
    lidar=add(c1,'lidar')
    horizontal=add(add(lidar,'scan'),'horizontal')
    for key,value in [('samples',source_n),('resolution',1),('min_angle',-math.pi),('max_angle',math.pi-2*math.pi/source_n)]:
        add(horizontal,key,value)
    rr=add(lidar,'range')
    for key,value in [('min',.05),('max',12.),('resolution',.001)]:
        add(rr,key,value)
# Evaluation-only instrumentation. Not exposed as autonomy inputs.
plugin=add(m,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
add(plugin,'topic','/evaluation/joints')
for l in m.findall('link'):
    sensor=add(l,'sensor',name=l.attrib['name']+'_odometry',type='imu') if l.attrib['name']=='base_link' else None
    if sensor is not None:
        add(sensor,'always_on','true');add(sensor,'update_rate',50);add(sensor,'topic','/evaluation/imu')
    for c in l.findall('collision'):
        sensor=add(l,'sensor',name=c.attrib['name']+'_contact',type='contact')
        add(sensor,'always_on','true');add(sensor,'update_rate',100)
        add(sensor,'topic','/world/bench/model/tt02_bumperless/link/'+l.attrib['name']+'/sensor/'+c.attrib['name']+'_contact/contact')
        add(add(sensor,'contact'),'collision',c.attrib['name'])
odom=add(m,'plugin',filename='gz-sim-odometry-publisher-system',name='gz::sim::systems::OdometryPublisher')
add(odom,'odom_topic','/evaluation/odometry');add(odom,'dimensions',3);add(odom,'odom_publish_frequency',50)
def write(root,path):
    path.parent.mkdir(parents=True,exist_ok=True); E.indent(root);E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
write(s,ROOT/'models/tt02_bumperless/model.sdf')
c=E.Element('model');add(c,'name','TT-02 bumperless prototype');add(c,'version','0.1');add(c,'sdf','model.sdf',version='1.9');write(c,ROOT/'models/tt02_bumperless/model.config')
world=E.Element('sdf',version='1.9');w=add(world,'world',name='bench')
for filename,name in [('gz-sim-physics-system','gz::sim::systems::Physics'),('gz-sim-user-commands-system','gz::sim::systems::UserCommands'),('gz-sim-scene-broadcaster-system','gz::sim::systems::SceneBroadcaster')]:add(w,'plugin',filename=filename,name=name)
for filename,name in [('gz-sim-contact-system','gz::sim::systems::Contact'),('gz-sim-imu-system','gz::sim::systems::Imu'),('gz-sim-sensors-system','gz::sim::systems::Sensors')]:
    plugin=add(w,'plugin',filename=filename,name=name)
    if filename=='gz-sim-sensors-system':add(plugin,'render_engine','ogre2')
add(w,'gravity','0 0 -9.8')
p=add(w,'physics',name='bench_physics',type='ignored');add(p,'max_step_size',0.001);add(p,'real_time_factor',1)
ground=add(w,'model',name='ground');add(ground,'static','true');g=add(ground,'link',name='ground_link');shape(g,'floor',(0,0,-0.025),(8,8,0.05),'0.35 0.35 0.35 1')
light=add(w,'light',name='sun',type='directional');pose(light,0,0,5);add(light,'direction','-0.5 0.2 -1');add(light,'diffuse','0.8 0.8 0.8 1')
pose(m,0,0,D/2+0.002);w.append(m)
# Separate rendering world: fixed display vehicle, no ground occlusion for underside.
# Cameras are evaluation-only, and not the proposed autonomy camera.
import copy
render=copy.deepcopy(world);rw=render.find('world');rw.set('name','render_bench')
rw.remove(rw.find("model[@name='ground']"))
rm=rw.find("model[@name='tt02_bumperless']");add(rm,'static','true')
# Display-only copy. Do not change physics world or claim physical clearance.
for l in rm.findall('link'):
    for c in l.findall('collision')+l.findall('sensor'):l.remove(c)
for p in rm.findall('plugin'):rm.remove(p)
for j in rm.findall('joint'):rm.remove(j)

target=(L/2,0,.055)
views={'front':(.65,0,.13),'rear':(-.40,0,.13),'left':(.1285,.58,.13),'right':(.1285,-.58,.13),'top':(.1285,0,.72),'bottom':(.1285,0,-.58),'oblique':(.52,.43,.38)}
for name,xyz in views.items():
    cam=add(rw,'model',name='view_'+name);add(cam,'static','true')
    dx,dy,dz=[target[j]-xyz[j] for j in range(3)]
    pose(cam,*xyz,0,-math.atan2(dz,math.hypot(dx,dy)),math.atan2(dy,dx))
    cl=add(cam,'link',name='camera_link');sen=add(cl,'sensor',name=name,type='camera')
    add(sen,'always_on','true');add(sen,'update_rate',5);add(sen,'topic','/evaluation/render/'+name)
    ca=add(sen,'camera');add(ca,'horizontal_fov',.9);im=add(ca,'image');add(im,'width',800);add(im,'height',600);add(im,'format','R8G8B8')
    clip=add(ca,'clip');add(clip,'near',.01);add(clip,'far',10)
    # Native subscriber is the sole image writer; avoid invalid colon filenames.
    (ROOT/'results/render'/name).mkdir(parents=True,exist_ok=True)
write(render,ROOT/'worlds/render_bench.sdf')
write(world,ROOT/'worlds/bench.sdf')
# Static COM and axle reactions (not measured tire loads).
points=[]
for l in m.findall('link'):
    lp=[float(v) for v in l.findtext('pose').split()[:3]]
    ip=[float(v) for v in l.findtext('inertial/pose','0 0 0 0 0 0').split()[:3]]
    points.append((float(l.findtext('inertial/mass')),[a+b for a,b in zip(lp,ip)]))
total=sum(p[0] for p in points)
com=[sum(p[0]*p[1][j] for p in points)/total for j in range(3)]
report={'mass_profile':args.mass,'collision_mode':args.collision,'mass_kg':total,'com_rear_axle_m':com,'com_ground_height_m':com[2]+D/2,'front_static_fraction':com[0]/L,'left_static_fraction':.5+com[1]/TRACK,'equivalent_limit_deg':28,'inner_candidate_deg':math.degrees(INNER_LIMIT),'outer_candidate_deg':math.degrees(OUTER_LIMIT),'rear_radius_m':R_MIN,'ackermann_samples':[{'command_deg':a,'left_right_deg':[math.degrees(v) for v in ackermann(math.radians(a))]} for a in range(-28,29)],'mass_parts':PARTS+(PAYLOAD if args.mass=='3kg' else []),'limitations':['All mass and mounting values provisional','C1 body and bracket modeled; other payloads remain provisional and optional visual proxies only; no mechanical clearance claim','Fixed-pose arm-support and upright load path candidate; no moving double wishbone or steering actuator; compound primitive or diagnostic mesh collision requires DART cavity and contact tests','Static reactions are analytical, not actual loads']}
out=ROOT/'results';out.mkdir(exist_ok=True);
manifest=[]
for l in m.findall('link'):
    for c in l.findall('collision'):
        name=l.attrib['name']; collision=c.attrib['name']
        manifest.append({'link':name,'collision':collision,'topic':f'/world/bench/model/tt02_bumperless/link/{name}/sensor/{collision}_contact/contact','wheel':name.endswith('_wheel') and (collision=='tire_collision' or collision.startswith('tire_segment_'))})
(out/'contact_manifest.json').write_text(json.dumps(manifest,indent=2))
report['c1_mount']={'enabled':args.mass=='3kg','rear_axle_x_m':C1_X,'y_m':0,'base_ground_m':C1_BASE+D/2,'scan_ground_m':C1_SCAN+D/2,'top_ground_m':C1_BASE+D/2+.0413,'sensor_mass_kg':.110,'hole_pitch_mm':43,'thread':'M2.5','max_engagement_mm':4,'occluder_proxies':args.lidar_occluders,'rolling_source':args.lidar_realistic_source,'status':'prototype; no runtime, mechanical, optical or actual fit validation'}
(out/'model_parameters.json').write_text(json.dumps(report,indent=2))
assert abs(total-(3.0 if args.mass=='3kg' else 1.14))<1e-9
print(json.dumps(report,indent=2))
print('Generated prototype; no runtime validation performed.')
