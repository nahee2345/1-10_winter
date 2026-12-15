"""Encoder/gyro fusion. No world pose input. Translation is still wheel-based;
gyro corrects heading, not longitudinal slip. No calibration from ground truth.
"""
import bisect,csv,math,sys,time
from c1_tracking import Pose

def gyro_at(rows,ts,t,max_gap=.06):
    i=bisect.bisect_left(ts,t)
    if i<len(ts) and abs(ts[i]-t)<1e-9:return rows[i][1]
    if i==0 or i==len(ts) or ts[i]-ts[i-1]>max_gap:return None
    a,b=rows[i-1],rows[i]
    return a[1]+(b[1]-a[1])*(t-a[0])/(b[0]-a[0])

def integrate(samples,gyro,curvature,weight=.9):
    """samples: timestamp, rear L/R wheel angles, front L/R steer angles.
    Angular rate z from native IMU, aligned to base_link. No absolute yaw.
    Return synchronized rows and IMU coverage; missing intervals remain invalid.
    """
    if not 0<=weight<=1:raise ValueError('invalid gyro weight')
    ts=[r[0] for r in gyro];out=[];x=y=h=0.;covered=0;old=None
    for t,l,r,sl,sr in samples:
        k=curvature(sl,sr)
        if old is None:
            old=(t,l,r,k);out.append((t,Pose(0.,0.,0.),0.,0.));continue
        t0,l0,r0,k0=old
        dt=t-t0
        if dt<=0:raise ValueError('nonmonotonic encoder')
        ds=.0335*((l-l0)+(r-r0))/2
        if dt>.15:raise ValueError('encoder gap exceeds .15 s')
        steering=ds*(k+k0)/2
        g0=gyro_at(gyro,ts,t0);g1=gyro_at(gyro,ts,t)
        if g0 is not None and g1 is not None:
            dyaw=(1-weight)*steering+weight*(g0+g1)*dt/2;covered+=1
        else:dyaw=steering
        if abs(dyaw)<1e-9:
            x+=ds*math.cos(h);y+=ds*math.sin(h)
        else:
            x+=ds/dyaw*(math.sin(h+dyaw)-math.sin(h))
            y+=ds/dyaw*(math.cos(h)-math.cos(h+dyaw))
        h=math.remainder(h+dyaw,2*math.pi)
        out.append((t,Pose(x,y,h),ds/dt,dyaw/dt));old=(t,l,r,k)
    return out,covered/max(1,len(out)-1)

def capture(path):
    from gz.transport13 import Node
    from gz.msgs10.imu_pb2 import IMU
    node=Node()
    with open(path,'w',buffering=1) as f:
        w=csv.writer(f);w.writerow(('sim_s','gyro_z_rad_s','accel_x_mps2'))
        def cb(msg):
            t=msg.header.stamp
            g=msg.angular_velocity.z;a=msg.linear_acceleration.x
            if math.isfinite(g) and math.isfinite(a):w.writerow((t.sec+t.nsec*1e-9,g,a))
        if not node.subscribe(IMU,'/hardware/imu',cb):raise RuntimeError('IMU subscription failed')
        while True:time.sleep(1)

def self_test():
    samples=[(i*.02,i*.02/.0335,i*.02/.0335,0.,0.) for i in range(51)]
    gyro=[(i*.02,.2) for i in range(51)]
    rows,coverage=integrate(samples,gyro,lambda a,b:0.,weight=1.)
    p=rows[-1][1]
    assert abs(p.yaw-.2)<1e-8 and abs(p.x-math.sin(.2)/.2)<1e-8
    assert coverage==1.
    base,c=integrate(samples,[],lambda a,b:0.)
    assert abs(base[-1][1].x-1.)<1e-8 and c==0.
    print('Encoder/gyro time alignment and arc integration PASS')
if __name__=='__main__':
    if len(sys.argv)==2:capture(sys.argv[1])
    else:self_test()
