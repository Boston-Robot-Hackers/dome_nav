import rosbag2_py,sys,math,numpy as np,pickle
from rclpy.serialization import deserialize_message as ds
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
ty={t.name:get_message(t.type) for t in r.get_all_topics_and_types()}
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2)); st=lambda h:h.stamp.sec+h.stamp.nanosec/1e9
o=[];mo=[];ob=[];sc=[];cv=[];maps=[];stat=[];log=[]
while r.has_next():
    t,d,s=r.read_next(); s/=1e9
    if t=='/odom': m=ds(d,ty[t]); o.append((s,st(m.header),m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation),m.twist.twist.linear.x,m.twist.twist.angular.z))
    elif t=='/cmd_vel': m=ds(d,ty[t]); cv.append((s,m.linear.x,m.angular.z))
    elif t=='/scan': m=ds(d,ty[t]); sc.append((s,st(m.header),m.angle_min,m.angle_increment,m.time_increment,m.scan_time,np.array(m.ranges,np.float32)))
    elif t=='/map': m=ds(d,ty[t]); maps.append((s,st(m.header),m.info.resolution,m.info.origin.position.x,m.info.origin.position.y,np.array(m.data,np.int8).reshape(m.info.height,m.info.width)))
    elif t=='/rosout': m=ds(d,ty[t]); log.append((s,m.level,m.name,m.msg))
    elif t in('/tf','/tf_static'):
        for x in ds(d,ty[t]).transforms:
            v=(s,st(x.header),x.transform.translation.x,x.transform.translation.y,yaw(x.transform.rotation)); k=(x.header.frame_id,x.child_frame_id)
            if t=='/tf_static': stat.append((k,v[2:],x.transform.rotation.x,x.transform.rotation.y))
            elif k==('map','odom'): mo.append(v)
            elif k[0]=='odom': ob.append(v)
pickle.dump(dict(o=np.array(o),mo=np.array(mo),ob=np.array(ob),sc=sc,cv=np.array(cv),maps=maps,stat=stat,log=log),open(sys.argv[2],'wb'))
