import pickle,sys,time,numpy as np,math,rclpy,heapq
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from builtin_interfaces.msg import Time
off=float(sys.argv[1]); out=sys.argv[2]
d=pickle.load(open(sys.argv[3],'rb')); t0=d['o'][0,1]; tend=t0+180
rclpy.init(); n=Node('replayer'); tl=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
ck=n.create_publisher(Clock,'/clock',10); sp=n.create_publisher(LaserScan,'/scan',qos_profile_sensor_data); tp=n.create_publisher(TFMessage,'/tf',100); ts=n.create_publisher(TFMessage,'/tf_static',tl)
maps=[];mo=[]
def st(t): return Time(sec=int(t),nanosec=int((t-int(t))*1e9))
def tr(t,p,c,x,y,h):
    m=TransformStamped(); m.header.stamp=st(t); m.header.frame_id=p; m.child_frame_id=c; m.transform.translation.x=float(x); m.transform.translation.y=float(y); m.transform.rotation.z=math.sin(h/2); m.transform.rotation.w=math.cos(h/2); return m
def ontf(m):
    for x in m.transforms:
        if x.header.frame_id=='map': q=x.transform.rotation; mo.append((x.header.stamp.sec+x.header.stamp.nanosec/1e9,x.transform.translation.x,x.transform.translation.y,2*math.atan2(q.z,q.w)))
n.create_subscription(OccupancyGrid,'/map',lambda m:maps.append(m),tl); n.create_subscription(TFMessage,'/tf',ontf,100)
ts.publish(TFMessage(transforms=[tr(t0,'base_footprint','laser',-.08,0,-math.pi/2)]))
ev=[(x[0],0,i) for i,x in enumerate(d['ob']) if x[0]<tend]+[(x[0],1,i) for i,x in enumerate(d['sc']) if t0<x[0]<tend]; ev.sort()
w=time.time()
while time.time()-w<12: ck.publish(Clock(clock=st(t0))); rclpy.spin_once(n,timeout_sec=.05)
w=time.time(); lc=0; subs=sp.get_subscription_count()
for t,k,i in ev:
    while time.time()-w<t-ev[0][0]: rclpy.spin_once(n,timeout_sec=.002)
    if t-lc>.01: ck.publish(Clock(clock=st(t))); lc=t
    if k==0: x=d['ob'][i]; tp.publish(TFMessage(transforms=[tr(x[1],'odom','base_footprint',*x[2:5])]))
    else:
        s=d['sc'][i]; m=LaserScan(); m.header.frame_id='laser'; m.header.stamp=st(s[1]+off); m.angle_min=s[2]; m.angle_increment=s[3]; m.angle_max=s[2]+s[3]*(len(s[6])-1); m.time_increment=s[4]; m.scan_time=s[5]; m.range_min=.02; m.range_max=12.; m.ranges=s[6].tolist(); sp.publish(m)
w=time.time()
while time.time()-w<14: t+=.05; ck.publish(Clock(clock=st(t))); rclpy.spin_once(n,timeout_sec=.05)
g=maps[-1]; pickle.dump(dict(mo=np.array(mo),map=np.array(g.data,np.int8).reshape(g.info.height,g.info.width),org=(g.info.origin.position.x,g.info.origin.position.y)),open(out,'wb'))
print(off,'subs',subs,'maps',len(maps),'shape',g.info.height,g.info.width)
