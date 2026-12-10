#!/usr/bin/env python3
"""Offline interface validation; never opens a ROS connection or emits aircraft commands."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from p2_drone.validation.visual_px4_probe import probe
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
with args.output.open('x') as stream:
 result=probe();json.dump(result,stream,indent=2);stream.write('\n')
print(json.dumps(result,indent=2))
