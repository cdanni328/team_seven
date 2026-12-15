"""Summarize transport age and localization correction intervals from ROS2 SQLite bags."""
import sqlite3
import sys
from pathlib import Path
from collections import defaultdict
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

for directory in sys.argv[1:]:
    path=next(Path(directory).glob('*.db3'))
    db=sqlite3.connect(f'file:{path}?mode=ro',uri=True)
    records=defaultdict(list)
    for topic,typ,number in db.execute("select name,type,id from topics where name in ('/scan','/odom','/tf','/track_slam/localization_ok')"):
        cls=get_message(typ)
        for ts,blob in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(number,)):
            msg=deserialize_message(blob,cls)
            if topic.endswith('_ok'):
                records[topic].append((ts,0,int(msg.data)))
                continue
            for item in msg.transforms if topic=='/tf' else [msg]:
                if topic=='/tf' and item.header.frame_id!='map':continue
                stamp=item.header.stamp
                records[topic].append((ts,(ts-stamp.sec*10**9-stamp.nanosec)/1e6,0))
    print(path.stem)
    for topic,rows in records.items():
        times,ages,state=np.array(rows).T
        print(topic,'interval p50/p95/max ms',np.round(np.percentile(np.diff(times)/1e6,[50,95,100]),1),
              'age p50/p95/max ms',('headerless' if topic.endswith('_ok') else np.round(np.percentile(ages,[50,95,100]),1)),
              'false',sum(state==0) if topic.endswith('_ok') else '-')
