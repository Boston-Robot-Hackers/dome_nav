import os,math,datetime as dt,bisect
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
P=os.path.expanduser("~/.dome/bags/stuck1")
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=P,storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
T={t.name:t.type for t in r.get_all_topics_and_types()}; f=lambda t:dt.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-4]
mo=None; od=None; V={"/cmd_vel_nav":[],"/cmd_vel_smoothed":[],"/cmd_vel_nav2":[]}; pose=[]; late=[]
while r.has_next():
    k,data,t=r.read_next(); t/=1e9
    if k in V:
        m=deserialize_message(data,get_message(T[k])); m=getattr(m,"twist",m); V[k].append((t,m.linear.x,m.angular.z))
    elif k=="/tf":
        for x in deserialize_message(data,get_message(T[k])).transforms:
            q=x.transform; th=2*math.atan2(q.rotation.z,q.rotation.w)
            if x.child_frame_id=="odom": mo=(q.translation.x,q.translation.y,th)
            if x.child_frame_id=="base_footprint":
                late.append((t-(x.header.stamp.sec+x.header.stamp.nanosec/1e9),t)); 
                if mo: pose.append((t,mo[0]+q.translation.x*math.cos(mo[2])-q.translation.y*math.sin(mo[2]),mo[1]+q.translation.x*math.sin(mo[2])+q.translation.y*math.cos(mo[2])))
    elif k in("/behavior_tree_log",):
        for e in deserialize_message(data,get_message(T[k])).event_log:
            if e.current_status in("FAILURE","SUCCESS","RUNNING") and e.node_name in("NavigateRecovery","FollowPath","ComputePathToPose","Spin","BackUp","Wait","ClearLocalCostmap-Context"): print(f(t),e.node_name,e.previous_status,"->",e.current_status)
    elif k=="/collision_monitor_state": m=deserialize_message(data,get_message(T[k])); print(f(t),"collision_monitor",m.action_type,m.polygon_name)
print("largest odom->base_footprint delay to the recorder:",sorted(late)[-1][0].__round__(2),f(sorted(late)[-1][1]))
for s in range(0,94,1):
    t0=pose[0][0]+s; i=bisect.bisect(pose,(t0,)); 
    if i>=len(pose): break
    row=[]
    for k in V:
        w=[x for x in V[k] if t0<=x[0]<t0+1]; row.append(f"{max((x[1] for x in w),key=abs):+.2f}/{len(w)}" if w else "  -  ")
    if any("/" in x for x in row): print(f(t0),f"({pose[i][1]:.2f},{pose[i][2]:.2f})",*row)
