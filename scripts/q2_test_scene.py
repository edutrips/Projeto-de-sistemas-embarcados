#!/usr/bin/env python3
"""Controlled STATIC scene setup. Grounded/disarmed only; never used by autonomy."""
import argparse,json,subprocess,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from p2_drone.validation.q2_reference import build_reference

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--mode',choices=['single','three','none'],required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    for topic,needle in [('vehicle_status','arming_state: 1'),('vehicle_land_detected','landed: True')]:
        text=subprocess.check_output(['/opt/px4-gazebo/bin/px4-listener',topic,'-n','1'],text=True,timeout=5)
        (a.output/(topic+'.txt')).write_text(text)
        if needle not in text:raise RuntimeError('scene setup requires landed and disarmed')
    layout={'red_01':[3,-1,1.2],'green_01':[3,0,1.2],'blue_01':[3,1,1.2]}
    if a.mode in ('single','none'):
        layout['green_01']=[8,8,1.2];layout['blue_01']=[8,-8,1.2]
    if a.mode=='none':layout['red_01']=[-8,8,1.2]
    commands=[]
    for name,position in layout.items():
        x,y,z=position
        req=f'name: "{name}" position {{ x: {x} y: {y} z: {z} }} orientation {{ w: 1 }}'
        cmd=['gz','service','-s','/world/q2_balloons/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','5000','--req',req]
        response=subprocess.check_output(cmd,text=True,timeout=8)
        commands.append(dict(command=cmd,response=response))
        if 'data: true' not in response:raise RuntimeError('static scene pose rejected')
    (a.output/'layout.json').write_text(json.dumps(dict(mode=a.mode,layout=layout,commands=commands,
        limitation='Other static models parked outside operational volume for single/none, never during a mission; only setup/evaluator reads their positions.'),indent=2))

if __name__=='__main__':main()
