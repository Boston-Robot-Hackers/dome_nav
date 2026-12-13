"""Lethal local cells far from every slam wall and lidar hit: where, when, and which depth points made them."""
import os,math,datetime as dt,collections,numpy as np,rosbag2_py
from scipy.ndimage import label,distance_transform_edt as edt
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2 as pc
P=os.path.expanduser("~/.dome/bags/stuck1"); cls={}
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=P,storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
T={t.name:t.type for t in r.get_all_topics_and_types()}; f=lambda t:dt.datetime.fromtimestamp(t).strftime("%H:%M:%S")
yaw=lambda q:2*math.atan2(q.z,q.w); tf={}; mp=None; pts=[]; hist=collections.defaultdict(list); frame=None; costs=[]
def mat(q): 
    x,y,z,w=q.rotation.x,q.rotation.y,q.rotation.z,q.rotation.w; M=np.eye(4)
    M[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]; M[:3,3]=[q.translation.x,q.translation.y,q.translation.z]; return M
def chain(child,root):
    M=np.eye(4)
    while child!=root: par,m=tf[child]; M=m@M; child=par
    return M
while r.has_next():
    k,d,t=r.read_next(); t/=1e9
    if k in("/tf","/tf_static"):
        for x in deserialize_message(d,get_message(T[k])).transforms: tf[x.child_frame_id]=(x.header.frame_id,mat(x.transform))
    elif k=="/map": mp=deserialize_message(d,get_message(T[k]))
    elif k=="/dome_nav/depth_marks":
        m=deserialize_message(d,get_message(T[k])); frame=m.header.frame_id
        if m.width and "odom" in tf:
            p=pc.read_points_numpy(m,["x","y","z"],skip_nans=True); 
            try: M=chain(frame,"odom"); B=chain(frame,"base_footprint")
            except KeyError: continue
            w=(M@np.c_[p,np.ones(len(p))].T).T; b=(B@np.c_[p,np.ones(len(p))].T).T; keep=(b[:,2]>.04)&(b[:,2]<.30)&(np.hypot(b[:,0],b[:,1])<1.5)
            pts.append((t,np.c_[w[keep,:2],b[keep,2],b[keep,0]]))
    elif k=="/local_costmap/costmap": costs.append((t,deserialize_message(d,get_message(T[k])),tf.get("odom"),tf.get("base_footprint")))
print("mark frame",frame,"; in-band points per cloud: median",int(np.median([len(p) for _,p in pts])),"of",len(pts),"clouds")
g=np.array(mp.data).reshape(mp.info.height,mp.info.width); D=edt(g<50)*mp.info.resolution; free=(g==0)
for want in("10:54:27","10:54:42","10:55:06","10:55:25"):
    t,m,mo,bp=next(c for c in costs if f(c[0])>=want); i=m.info; a=np.array(m.data).reshape(i.height,i.width)>=100; O=mo[1]; rob=bp[1][:2,3]
    rr,cc=np.nonzero(a); X=i.origin.position.x+(cc+.5)*i.resolution; Y=i.origin.position.y+(rr+.5)*i.resolution; W=(O@np.c_[X,Y,0*X,0*X+1].T).T
    mc=((W[:,0]-mp.info.origin.position.x)/mp.info.resolution).astype(int); mr=((W[:,1]-mp.info.origin.position.y)/mp.info.resolution).astype(int); ok=(mr>=0)&(mc>=0)&(mr<g.shape[0])&(mc<g.shape[1])
    open_=np.zeros(len(X),bool); open_[ok]=free[mr[ok],mc[ok]]&(D[mr[ok],mc[ok]]>.15)
    b=np.zeros_like(a); b[rr[open_],cc[open_]]=True; L,n=label(b,np.ones((3,3))); print(f"\n{want}: blocked cells {a.sum()}, on floor the map calls open: {open_.sum()} in {n} patches")
    for j in range(1,n+1):
        q=np.argwhere(L==j); cx=i.origin.position.x+(q[:,1].mean()+.5)*i.resolution; cy=i.origin.position.y+(q[:,0].mean()+.5)*i.resolution; dr=math.hypot(cx-rob[0],cy-rob[1])
        if dr>1.2: continue
        hit=[(tt,p[np.hypot(p[:,0]-cx,p[:,1]-cy)<.1]) for tt,p in pts if tt<=t]; hit=[(tt,h) for tt,h in hit if len(h)]
        print(f"  odom ({cx:.2f},{cy:.2f}) {len(q)} cells, {dr:.2f} m from robot; depth points there in {len(hit)} clouds"+(f", last {f(hit[-1][0])}, heights {np.median(np.concatenate([h[:,2] for _,h in hit]))*100:.0f} cm median, range ahead {np.median(np.concatenate([h[:,3] for _,h in hit])):.2f} m" if hit else ""))
