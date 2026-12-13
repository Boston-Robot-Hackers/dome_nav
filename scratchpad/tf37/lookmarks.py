"""Read-only: local costmap cells that are lethal but free in the slam map, and depth marks."""
import sys,time,math,numpy as np,rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data as Q
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc
from tf2_ros import Buffer,TransformListener
rclpy.init(); n=rclpy.create_node("look_marks"); got={}; marks=[]
L=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid,"/map",lambda m:got.__setitem__("map",m),L)
n.create_subscription(OccupancyGrid,"/local_costmap/costmap",lambda m:got.__setitem__("loc",m),L)
n.create_subscription(PointCloud2,"/dome_nav/depth_marks",lambda m:marks.append((m.header.frame_id,pc.read_points_numpy(m,["x","y","z"],skip_nans=True) if m.width else np.zeros((0,3)))),Q)
b=Buffer(); TransformListener(b,n); end=time.time()+25
while time.time()<end: rclpy.spin_once(n,timeout_sec=.1)
print("got",list(got),"mark clouds",len(marks),"points per cloud min/mean/max",[f([len(p) for _,p in marks]) for f in (min,np.mean,max)] if marks else None)
t=b.lookup_transform("map","base_link",rclpy.time.Time()).transform; yaw=math.degrees(2*math.atan2(t.rotation.z,t.rotation.w)); print("robot",round(t.translation.x,2),round(t.translation.y,2),"yaw",round(yaw))
if len(got)==2:
    lo,mp=got["loc"],got["map"]; T=b.lookup_transform("map",lo.header.frame_id,rclpy.time.Time()).transform; a=2*math.atan2(T.rotation.z,T.rotation.w)
    g=np.array(lo.data).reshape(lo.info.height,lo.info.width); m=np.array(mp.data).reshape(mp.info.height,mp.info.width); walls=np.argwhere(m>=50)
    out=[]
    for r,c in np.argwhere(g>=100):
        x=lo.info.origin.position.x+(c+.5)*lo.info.resolution; y=lo.info.origin.position.y+(r+.5)*lo.info.resolution
        X=T.translation.x+x*math.cos(a)-y*math.sin(a); Y=T.translation.y+x*math.sin(a)+y*math.cos(a)
        rr=(Y-mp.info.origin.position.y)/mp.info.resolution; cc=(X-mp.info.origin.position.x)/mp.info.resolution
        d=np.hypot(walls[:,0]+.5-rr,walls[:,1]+.5-cc).min()*mp.info.resolution
        if d>0.2: out.append((round(X,2),round(Y,2),round(float(d),2)))
    print("lethal cells",int((g>=100).sum()),"of which >0.2 m from any wall in the map:",len(out)); print(out[:40])
