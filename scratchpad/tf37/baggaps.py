import sys,os,datetime as dt,collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
P=os.path.expanduser("~/.dome/bags/stuck1")
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=P,storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
T={t.name:t.type for t in r.get_all_topics_and_types()}
last={}; lasts={}; gaps=collections.defaultdict(list); n=collections.Counter(); f=lambda t:dt.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-4]
first=None
while r.has_next():
    k,data,t=r.read_next(); t/=1e9; first=first or t; n[k]+=1; keys=[(k,None)]
    if k in("/odom","/scan"): m=deserialize_message(data,get_message(T[k])); keys=[(k,m.header.stamp.sec+m.header.stamp.nanosec/1e9)]
    if k=="/tf":
        m=deserialize_message(data,get_message(T[k])); keys=[(f"/tf {x.header.frame_id}->{x.child_frame_id}",x.header.stamp.sec+x.header.stamp.nanosec/1e9) for x in m.transforms]
    if k=="/goal_pose": m=deserialize_message(data,get_message(T[k])); print("goal",f(t),m.pose.position.x,m.pose.position.y)
    for key,s in keys:
        if key in last and t-last[key]>0.6: gaps[key].append((f(last[key]),round(t-last[key],2),None if s is None else round(s-lasts[key],2)))
        last[key]=t; lasts[key]=s
print("bag",f(first),"to",f(t)); print(dict(n))
for k in gaps:
    if k in("/odom","/scan","/dome_nav/depth_marks","/cmd_vel","/cmd_vel_nav","/cmd_vel_nav2") or k.startswith("/tf "): print(k,"(last msg, gap s, stamp gap s)",gaps[k][:12])
