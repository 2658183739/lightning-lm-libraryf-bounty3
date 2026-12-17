"""Deterministic synthetic RoboSense-like indoor corner. Not a real dataset."""
import sys
from pathlib import Path
import numpy as np
from sensor_msgs.msg import Imu,PointCloud2,PointField
from rclpy.serialization import serialize_message
import rosbag2_py as bag

# 2s static, 2s ramp to 1.6m/s, straight to x=80; 90 deg left bend over 5s,
# straight 24m and stop. Quarter turn is tangent continuous.
def truth(t):
    t=np.asarray(t)
    w=np.pi/10
    r=1.6/w
    h=w*np.clip(t-53,0,5)
    x=np.where(t<4,.4*np.maximum(t-2,0)**2,np.minimum(t-3,50)*1.6)+r*np.sin(h)
    y=r*(1-np.cos(h))+1.6*np.clip(t-58,0,14)+1.6*np.clip(t-72,0,2)-.4*np.clip(t-72,0,2)**2
    return x,y,h

def generate(folder):
    rng=np.random.default_rng(76619)
    dt=np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4'),('ring','<u2'),('timestamp','<f8')])
    fields=[PointField(name=n,offset=dt.fields[n][1],datatype=k,count=1) for n,k in zip(dt.names,[7,7,7,7,4,8])]
    writer=bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=folder,storage_id='sqlite3'),bag.ConverterOptions('cdr','cdr'))
    for topic,typ in [('/IMU','Imu'),('/LIDAR/POINTS','PointCloud2')]:
        writer.create_topic(bag.TopicMetadata(name=topic,type='sensor_msgs/msg/'+typ,serialization_format='cdr'))
    base=1700000000
    def write(topic,m,idx):
        ts=base*10**9+idx*5000000
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(ts,10**9)
        m.header.frame_id='lidar'
        writer.write(topic,serialize_message(m),ts)
    # Vertical and horizontal plane segments, sparse alcove fronts and door jambs.
    vx=[(-4,-2,2),(87,-2,35),(83,2,35)]
    vy=[(-2,-4,87),(2,-4,83),(35,83,87)]
    for j,start in enumerate([3,9,14,22,29,37,43,50,61,69,74,78]):
        s=(-1)**j
        for xx in [start,start+.45]:vx.append((xx,min(1.61*s,2*s),max(1.61*s,2*s)))
        vy.append((1.61*s,start,start+.45))
    for yy in [8,14,21,28]:
        vy.extend([(yy,83,83.5),(yy+.5,83,83.5)])
        vx.append((83.5,yy,yy+.5))
    # Connect the original passage to two actual rectangular rooms,
    # leaving the trajectory, returns, IMU and scoring grid unchanged.
    vx=[v for v in vx if v[0] > -4 and not(v[0]<10 or 38<v[0]<54)]
    vy=[v for v in vy if (v[0] not in (-2,2)) and not(v[2] <= 10 or (38 < v[1] < 54))]
    vx.append((-4,-6,6))
    for x0 in (10,38,54):
        vx.extend([(x0,-6,-2),(x0,2,6)])
    for sign in (-1,1):
        vy.extend([(sign*6,-4,10),(sign*2,10,38),(sign*6,38,54),(sign*2,54,85-2*sign)])
    ring=np.tile(np.arange(32),360)
    pitch=np.radians(-25+40*ring/31)
    phase=np.arange(len(ring))/len(ring)
    for idx in range(76*200+1):
        t=idx/200
        imu=Imu()
        imu.angular_velocity.z=float((np.pi/10 if 53<=t<58 else 0)+rng.normal(0,1e-4))
        imu.linear_acceleration.x=float((.8 if 2<=t<4 else -.8 if 72<=t<74 else 0)+rng.normal(0,.002))
        imu.linear_acceleration.y=float((1.6*np.pi/10 if 53<=t<58 else 0)+rng.normal(0,.002))
        imu.linear_acceleration.z=float(9.81+rng.normal(0,.002))
        write('/IMU',imu,idx)
        if idx%20 or t>=76:continue
        ts=t+phase*.1
        x,y,h=truth(ts)
        a=phase*2*np.pi+rng.uniform(-.008,.008)
        dx=np.cos(a+h)*np.cos(pitch)
        dy=np.sin(a+h)*np.cos(pitch)
        dz=np.sin(pitch)
        depth=np.where(dz>0,2.,-1.)/dz
        for walls,px,py,u,v in [(vx,x,y,dx,dy),(vy,y,x,dy,dx)]:
            for pos,lo,hi in walls:
                if abs(pos-px[0])>36:continue
                d=(pos-px)/u
                z=py+v*d
                np.minimum(depth,d,out=depth,where=(d>0)&(z>=lo)&(z<=hi))
        keep=depth<35
        depth+=rng.normal(0,.007,len(depth))
        arr=np.empty(len(ring),dt)
        arr['x']=depth*np.cos(a)*np.cos(pitch);arr['y']=depth*np.sin(a)*np.cos(pitch)
        arr['z']=depth*dz;arr['intensity']=20;arr['ring']=ring;arr['timestamp']=base+ts
        arr=arr[keep]
        msg=PointCloud2(height=1,width=len(arr),fields=fields,point_step=dt.itemsize,row_step=dt.itemsize*len(arr),is_dense=True)
        msg.data.frombytes(arr.tobytes())
        write('/LIDAR/POINTS',msg,idx)
    del writer

if __name__=='__main__':generate(sys.argv[1])
