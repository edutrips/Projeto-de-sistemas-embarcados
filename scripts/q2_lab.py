#!/usr/bin/env python3
"""Gazebo-only static balloon relocation experiment. NEVER commands the aircraft.

Run inside the Q2 container with ROS entrypoint and the vision venv. The detector
is a separate image-only process. Scene poses appear only in this test harness.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import numpy as np
from p2_drone.validation.balloon_metrics import camera_pose

CASES=[
    ('near_axis',[0,0,.70]),('mid_axis',[0,0,1.4]),('far_axis',[0,0,4.5]),
    ('right_off_axis',[.7,-.15,2]),('left_off_axis',[-.8,.15,2.7]),
    ('near_off_axis',[.35,.05,.9]),('near_complete',[0,0,.45]),
    ('near_clipped',[0,0,.35]),('edge_clipped',[1.4,0,1]),('no_target',None),
]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=3)
    parser.add_argument('--start-index',type=int,default=0,help='Resume a preserved aborted experiment without repeating acquired poses')
    args=parser.parse_args()
    if not np.isfinite(args.duration) or args.duration<2: parser.error('duration must be >=2 finite seconds')
    args.output.mkdir(parents=True,exist_ok=False)
    root=Path(__file__).resolve().parents[1]
    def reference(name):
        path=args.output/name
        subprocess.run(['python3',str(root/'scripts/q2_reference.py'),'--output',str(path)],check=True,timeout=15)
        return json.loads(path.read_text())
    initial=reference('original_reference.json')
    # Safety gate for these laboratory poses: X500 must remain at its known ground pose.
    if abs(initial['body_origin_world_m'][2]-.227)>.03:
        raise RuntimeError('vehicle is not at the verified ground pose')
    ids={b['id'] for b in initial['balloons']}
    if ids!={'red_01','green_01','blue_01'}: raise RuntimeError('unexpected laboratory scene')
    camera,rotation=camera_pose(initial)
    sha=hashlib.sha256((root/'configs/perception.yaml').read_bytes()).hexdigest()
    plan=dict(split='holdout; no fitting on these samples',config_sha256=sha,cases=CASES[args.start_index:],
              commands='only Gazebo set_pose on static balloon models; no aircraft commands',
              identity_matching='isolated red_01 per case; color+one candidate, static pose timestamp brackets')
    (args.output/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
    commands=[]
    def move(identity,position):
        if identity not in ids: raise ValueError('only original static balloons may be moved')
        x,y,z=map(float,position)
        if not all(np.isfinite([x,y,z])) or z<.25: raise ValueError('invalid/underground sphere pose')
        request=f'name: "{identity}" position {{ x: {x:.15g} y: {y:.15g} z: {z:.15g} }} orientation {{ w: 1 }}'
        command=['gz','service','-s','/world/q2_balloons/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','5000','--req',request]
        result=subprocess.run(command,text=True,capture_output=True,timeout=8,check=True)
        commands.append(dict(identity=identity,position_world_m=[x,y,z],response=result.stdout))
        (args.output/'pose_commands.json').write_text(json.dumps(commands,indent=2)+'\n')
        if 'data: true' not in result.stdout: raise RuntimeError('Gazebo pose service refused')
    try:
        move('green_01',[3,10,1.2]);move('blue_01',[3,-10,1.2])
        for name,optical in CASES[args.start_index:]:
            # Known reference controls the experiment, never detector inputs.
            world=[3,12,1.2] if optical is None else camera+rotation@optical
            move('red_01',world)
            time.sleep(.5)
            before=reference(name+'_before.json')
            with (args.output/(name+'_console.log')).open('x') as console:
                command=[sys.executable,str(root/'scripts/q2_perception.py'),'--config',str(root/'configs/perception.yaml'),
                         '--duration',str(args.duration),'--save-interval','1','--output',str(args.output/name)]
                code=subprocess.run(command,stdout=console,stderr=subprocess.STDOUT,timeout=args.duration+15).returncode
            reference(name+'_after.json')
            if code not in (0,2): raise RuntimeError(f'{name}: detector crashed ({code})')
    finally:
        errors=[]
        for b in initial['balloons']:
            try: move(b['id'],b['position_world_m'])
            except Exception as exc: errors.append(str(exc))
        reference('restored_reference.json')
        (args.output/'restoration.json').write_text(json.dumps(dict(errors=errors,restored=not errors),indent=2)+'\n')
        if errors: raise RuntimeError('laboratory scene restoration failed: '+str(errors))


if __name__=='__main__': main()
