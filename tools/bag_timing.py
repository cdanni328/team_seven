"""Summarize ROS transport, matcher stages and planner input ages (milliseconds)."""
import argparse
from collections import Counter, defaultdict
from contextlib import closing
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def summarize(directory):
    series = defaultdict(list)
    counts = Counter()
    correction_sources = {}
    uses = []
    previous = {}
    request = 'unknown'
    for path in sorted(directory.glob('*.db3'), key=lambda p: int(p.stem.rsplit('_', 1)[-1])):
        with closing(sqlite3.connect(f'{path.resolve().as_uri()}?mode=ro', uri=True)) as db:
            topics = {idx: (name, get_message(typ)) for idx, name, typ in db.execute(
                'SELECT id, name, type FROM topics') if name in (
                    '/scan', '/odom', '/tf', '/track_slam/localization_ok', '/lap_planner/request',
                    '/track_slam/localization_timing', '/track_slam/correction_source', '/lap_planner/input_timing')}
            if not topics:
                continue
            ids = ','.join(str(key) for key in topics)
            for ts, idx, blob in db.execute(
                    f'SELECT timestamp, topic_id, data FROM messages WHERE topic_id IN ({ids}) ORDER BY timestamp,id'):
                name, typ = topics[idx]
                msg = deserialize_message(blob, typ)
                if name == '/lap_planner/request':
                    request = msg.data
                    continue
                if name == '/track_slam/correction_source':
                    correction_sources[ns(msg.header.stamp)] = ns(msg.time_ref)
                    continue
                if name == '/track_slam/localization_timing':
                    for field in ('tf_ms', 'preparation_ms', 'match_ms'):
                        series[field].append(getattr(msg, field))
                    series['first beam to match finished'].append((ns(msg.finished) - ns(msg.header.stamp)) / 1e6)
                    counts['matched scans'] += 1
                    counts['deskewed scans'] += msg.deskewed
                    counts['invalid matches'] += not msg.valid
                    continue
                if name == '/lap_planner/input_timing':
                    if msg.inputs_ready and ns(msg.map_tf_stamp):
                        uses.append((ns(msg.header.stamp), ns(msg.map_tf_stamp), request))
                    counts['planner ticks'] += 1
                    counts['inputs not ready'] += not msg.inputs_ready
                    for field in ('obstacle_scan', 'latest_valid_match_scan', 'map_tf_stamp'):
                        stamp = ns(getattr(msg, field))
                        if stamp:
                            age = (ns(msg.header.stamp) - stamp) / 1e6
                            series['planner ' + field].append(age)
                            if request == 'approach':
                                series['approach ' + field].append(age)
                    continue
                if name == '/tf':
                    headers = [t.header for t in msg.transforms if t.header.frame_id == 'map'
                               and t.child_frame_id == 'odom']
                    if not headers:
                        continue
                elif name.endswith('_ok'):
                    headers = []
                    counts['localization_ok false'] += not msg.data
                else:
                    headers = [msg.header]
                for header in headers:
                    series[name + ' recorded age'].append((ts - ns(header.stamp)) / 1e6)
                if name in previous:
                    series[name + ' interval'].append((ts - previous[name]) / 1e6)
                previous[name] = ts
    for tick, tf_stamp, mode in uses:
        source = correction_sources.get(tf_stamp)
        if source:
            age = (tick - source) / 1e6
            series['planner applied correction scan'].append(age)
            if mode == 'approach':
                series['approach applied correction scan'].append(age)
        else:
            counts['unmatched or seed correction'] += 1
    print(directory.name, dict(counts))
    for key, values in sorted(series.items()):
        print(key, 'samples', len(values), 'p50/p95/p99/max ms',
              np.round(np.percentile(values, [50, 95, 99, 100]), 2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path, nargs='+')
    for bag in parser.parse_args().bags:
        summarize(bag)
