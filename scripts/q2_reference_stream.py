#!/usr/bin/env python3
"""Independent Gazebo pose recorder, NEVER imported by autonomy. Run separately."""
import argparse,json,signal,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))

def main():
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    from google.protobuf.json_format import MessageToDict
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--duration',type=float,default=700);p.add_argument('--frequency',type=float,default=20)
    a=p.parse_args()
    if a.output.exists():p.error('refusing overwrite')
    stopped=[False]
    for s in (signal.SIGINT,signal.SIGTERM):signal.signal(s,lambda *_:stopped.__setitem__(0,True))
    node=Node();last=[-1.];count=[0]
    with a.output.open('x') as stream:
        def receive(msg):
            stamp=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
            if stamp-last[0]<1/a.frequency:return
            last[0]=stamp;count[0]+=1
            stream.write(json.dumps(dict(host_s=time.monotonic(),sim_s=stamp,
                raw=MessageToDict(msg,preserving_proto_field_name=True)))+'\n');stream.flush()
        if not node.subscribe(Pose_V,'/world/q2_balloons/pose/info',receive):raise RuntimeError('reference subscription failed')
        end=time.monotonic()+a.duration
        while time.monotonic()<end and not stopped[0]:time.sleep(.1)
        node.unsubscribe('/world/q2_balloons/pose/info')
    print(json.dumps(dict(samples=count[0],last_sim_s=last[0],reference_only=True)))

if __name__=='__main__':main()
