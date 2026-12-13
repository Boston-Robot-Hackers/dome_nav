import os,math,datetime as dt,numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2 as pc
P=os.path.expanduser("~/.dome/bags/stuck1")
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=P,storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
T={t.name:t.type for t in r.get_all_topics_and_types()}
WANT=["10:54:42","10:55:06","10:55:25"]; done=set(); S={}; pose=None; tflaser=None
def yaw(q): return 2*math.atan2(q.z,q.w)
while r.has_next():
    k,d,t=r.read_next(); clock=dt.datetime.fromtimestamp(t/1e9).strftime("%H:%M:%S")
    if k in("/local_costmap/costmap","/local_costmap/voxel_layer","/scan","/plan","/goal_pose","/dome_nav/depth_marks"): S[k]=deserialize_message(d,get_message(T[k]))
    if k in("/tf","/tf_static"):
        for x in deserialize_message(d,get_message(T[k])).transforms:
            q=x.transform
            if x.child_frame_id=="base_footprint": pose=(q.translation.x,q.translation.y,yaw(q.rotation))
            if x.child_frame_id=="laser" : tflaser=(q.translation.x,q.translation.y,yaw(q.rotation),x.header.frame_id)
            if x.child_frame_id=="odom": mo=(q.translation.x,q.translation.y,yaw(q.rotation))
    if clock in WANT and clock not in done and k=="/local_costmap/costmap":
        done.add(clock); m=S[k]; i=m.info; g=np.array(m.data).reshape(i.height,i.width); g2=[[("#" if v>=100 else "X" if v>=99 else "+" if v>=50 else "-" if v>0 else ".") for v in row] for row in g]
        def put(x,y,ch):
            c=int((x-i.origin.position.x)/i.resolution); rr=int((y-i.origin.position.y)/i.resolution)
            if 0<=c<i.width and 0<=rr<i.height: g2[rr][c]=ch
        s=S["/scan"]; px,py,pa=pose; lx,ly,la,_=tflaser; n=0
        for j,v in enumerate(s.ranges):
            if s.range_min<v<s.range_max:
                a=s.angle_min+j*s.angle_increment+la; X=lx+v*math.cos(a); Y=ly+v*math.sin(a); put(px+X*math.cos(pa)-Y*math.sin(pa),py+X*math.sin(pa)+Y*math.cos(pa),"L")
        if "/plan" in S and S["/plan"].poses:
            for p in S["/plan"].poses[::3]:
                x,y=p.pose.position.x,p.pose.position.y
                if S["/plan"].header.frame_id=="map": dx,dy=x-mo[0],y-mo[1]; x,y=dx*math.cos(mo[2])+dy*math.sin(mo[2]),-dx*math.sin(mo[2])+dy*math.cos(mo[2])
                put(x,y,"o")
        q=S["/goal_pose"].pose.position; put(px,py,"R"); put(px+.15*math.cos(pa),py+.15*math.sin(pa),">"); put(q.x,q.y,"G")
        c=int((px-i.origin.position.x)/i.resolution); rr=int((py-i.origin.position.y)/i.resolution)
        dm=S["/dome_nav/depth_marks"]; print(clock,"robot odom",[round(v,2) for v in pose],"goal",round(q.x,2),round(q.y,2),"dist",round(math.hypot(q.x-px,q.y-py),2),"cost under robot",g[rr,c],"frame",m.header.frame_id,"| L lidar, # lethal, X no-go, +/- cost, o plan")
        print("\n".join("".join(row) for row in g2[::-1]))
