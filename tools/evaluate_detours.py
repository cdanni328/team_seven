"""Run two-box bicycle-model laps on the December 16 saved course."""
import argparse
import csv
import math
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from lap_planner.avoidance import LocalAvoidance
from lap_planner.build import BuildParams
from lap_planner.corridor import GridMap
from lap_planner.course_archive import load_course
from lap_planner.tracker import PathTracker, TrackerParams

course, route, speeds = load_course(Path('maps/track_20261216_010305_vcap5.zip'), 'map')
grid = GridMap.from_msg(course.grid, inflate_cells=0)


def run(seed, delay_steps=1):
    rng = np.random.default_rng(seed)
    base = PathTracker(route, speeds, TrackerParams(max_steer=.41, speed_step=.08, start_speed=.8, q_l1=.28, m_l1=.06, l1_min=.28, predict_t=.04))
    planner = LocalAvoidance(base, grid, BuildParams(max_steer=.41), body=(.08,.40),
                             obstacle_margin=.10, wall_margin=.05, cell_pad=.02, block_margin=.07,
                             obstacle_depth=.30, rejoin_distance=2.5, detour_speed_ratio=.36, detour_l1=.22, opt_timeout=.5)
    boxes = []
    stations = (rng.uniform(6.2,8.0), rng.uniform(9.4,11.1))
    offsets = rng.uniform(-.22,.22,2)
    for s, d in zip(stations, offsets):
        i = np.searchsorted(base.s,s)
        n = planner.normals[i]
        tangent = np.array([n[1],-n[0]])
        center = base.point_at(s) + d*n
        face = center - .14*tangent + np.linspace(-.1,.1,15)[:,None]*n
        boxes.append((center,tangent,n,face))
    x,y = route[0]
    yaw = base.yaw[0]
    v = steer = progress = last = 0.
    failures = 0
    status = 'timeout'
    submitted = None
    for step in range(800):
        xy = np.array([x,y])
        heading = np.array([math.cos(yaw),math.sin(yaw)])
        scan = np.vstack([b[3] for b in boxes if 0 < (b[0]-xy)@heading and np.linalg.norm(b[0]-xy)<4] or [np.empty((0,2))])
        # Release each finished solve after a fixed simulated processing delay.
        pending = planner.future
        if pending and step - submitted < delay_steps:
            follow = planner.detour or base
            state = 'blocked'
        else:
            follow, state = planner.update(step*.05,xy,scan,yaw=yaw)
            if planner.future is not None and planner.future is not pending:
                submitted = step
                if planner.future.result() is None:
                    failures += 1
        cmd,angle,*_ = follow.step(step*.05,x,y,yaw,v,steer,0.)
        if state=='blocked':
            cmd=min(cmd,math.sqrt(5*max(0.,(planner.block_distance or 0.)-1.)))
        v += np.clip(cmd-v,-.15,.10)
        steer += np.clip(angle-steer,-.15,.15)
        x,y = xy + .05*v*heading
        yaw += .05*v*math.tan(steer)/.33
        lateral = np.array([-heading[1],heading[0]])
        car = xy + .16*heading
        # Separating-axis test for the two oriented rectangles.
        if any(all(abs((car-c)@a) <= .24*abs(heading@a)+.15*abs(lateral@a)+.14*abs(t@a)+.1*abs(n@a)
                   for a in (heading,lateral,t,n)) for c,t,n,_ in boxes):
            status='box';break
        corners=car+np.array([u*heading+w*lateral for u in (-.24,.24) for w in (-.15,.15)])
        if grid.is_obstacle(corners).any():
            status='boundary';break
        station=planner.station(xy)[0]
        progress+=(station-last+base.L/2)%base.L-base.L/2
        last=station
        if progress>=base.L:
            status='lap';break
        if step>50 and state=='blocked' and v<.001:
            status='blocked';break
    planner.close()
    return (seed,*stations,*offsets,status,failures,round(progress,2))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--start',type=int,default=0)
    parser.add_argument('--count',type=int,default=100)
    parser.add_argument('--delay-steps',type=int,default=1)
    args=parser.parse_args()
    with open(args.output,'w') as f, Pool(4) as pool:
        writer=csv.writer(f,lineterminator='\n')
        writer.writerow(('seed','station1','station2','offset1','offset2','result','failed_plans','progress_m'))
        for row in pool.starmap(run,[(seed,args.delay_steps) for seed in range(args.start,args.start+args.count)]):
            writer.writerow(row)
            f.flush()
