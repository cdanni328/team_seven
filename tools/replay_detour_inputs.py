"""Compare standalone planning outcomes near incidents using timestamped raw scans."""
import csv
import math
import sqlite3
import sys
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from evaluate_detours import LocalAvoidance, BuildParams, PathTracker, route, speeds, grid

def transform(points, pose):
    c,s=np.cos(pose[2]),np.sin(pose[2])
    return points @ np.array([[c,s],[-s,c]]) + pose[:2]

def pose(p,q):
    return [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))]

def replay(directory):
    db=sqlite3.connect('file:'+str(next(directory.glob('*.db3')))+'?mode=ro',uri=True)
    origin=db.execute('select min(timestamp) from messages').fetchone()[0]
    odom,corrections,scans=[],[],[]
    for name,typ,idx in db.execute("select name,type,id from topics where name in ('/scan','/odom','/tf')"):
        cls=get_message(typ)
        for ts,blob in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(idx,)):
            t=(ts-origin)*1e-9
            msg=deserialize_message(blob,cls)
            if name=='/tf':
                for tr in msg.transforms:
                    if tr.header.frame_id=='map' and tr.child_frame_id=='odom':
                        corrections.append([t,*pose(tr.transform.translation,tr.transform.rotation)])
            else:
                stamp=(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec-origin)*1e-9
                if name=='/odom':odom.append([stamp,*pose(msg.pose.pose.position,msg.pose.pose.orientation)])
                else:scans.append((t,stamp,msg))
    odom=np.array(odom);odom[:,3]=np.unwrap(odom[:,3]);corrections=np.array(corrections)
    def at(t):
        return np.array([np.interp(t,odom[:,0],col) for col in odom[:,1:].T])
    base=PathTracker(route,speeds)
    pl=LocalAvoidance(base,grid,BuildParams(max_steer=.41),body=(.08,.40),obstacle_margin=.10,
                      wall_margin=.05,cell_pad=.02,obstacle_depth=.30,rejoin_distance=2.5,opt_timeout=.5)
    from lap_planner.corridor import GridMap
    from evaluate_detours import course
    known=GridMap.from_msg(course.grid)
    for t,stamp,msg in scans[::4]:
        if not ((58.8<t<63.2) if directory.name.endswith('103') else (52<t<58 or 82<t<86.5)):continue
        mp=corrections[np.searchsorted(corrections[:,0],t)-1,1:]
        od=at(t);xy=transform(od[:2],mp);yaw=od[2]+mp[2]
        r=np.array(msg.ranges); a=msg.angle_min+np.arange(len(r))*msg.angle_increment
        ok=(r>max(.01,msg.range_min))&(r<min(4,msg.range_max))
        pts=transform(transform(np.c_[.297+r[ok]*np.cos(a[ok]),r[ok]*np.sin(a[ok])],at(stamp)),mp)
        pts=pts[known.clearance(pts)>.10]
        station=pl.station(xy)[0]; d,idx=pl.tree.query(pts);ahead=(base.s[idx]-station)%base.L
        hit=(d<pl.params.margin)&(ahead<pl.lookahead)
        if sum(hit)<3:continue
        res=pl.plan(station,pts,idx,ahead,hit,(*xy,yaw))
        yield directory.name,round(t,3),round(station,2),int(res is not None),pl.last_failure
    pl.close()

if __name__=='__main__':
    writer=csv.writer(sys.stdout,lineterminator='\n')
    writer.writerow(('bag','time','station','solved','reason'))
    for arg in sys.argv[1:]:writer.writerows(replay(Path(arg)))
