#!/usr/bin/env python3
"""Q2-03 kinematic-only CLI. No option to activate PX4 or physical aircraft."""
from pathlib import Path
import argparse,json,sys,signal
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from p2_drone.balloon.config import load_config
from p2_drone.simulation.balloon_mission import run_scenario,SCENARIOS


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default='configs/balloon_mission.yaml')
    p.add_argument('--scenario',choices=SCENARIOS,default='three')
    p.add_argument('--profile',choices=['development','official'],default='development')
    p.add_argument('--hold',type=float,help='Development only; logical seconds, not wall duration')
    p.add_argument('--official-logic-test',action='store_true',help='Artificial certified-clearance fixture; NEVER validates geometry')
    p.add_argument('--cancel-after',type=float,help='Request cancellation after logical seconds; Ctrl-C also cancels safely')
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if args.official_logic_test and args.profile!='official': p.error('--official-logic-test requires --profile official')
    config=load_config(args.config,args.profile,args.hold)
    cancelled=[False]
    old={s:signal.signal(s,lambda *_:cancelled.__setitem__(0,True)) for s in (signal.SIGINT,signal.SIGTERM)}
    try:
        summary,_=run_scenario(config,args.scenario,output=args.output,official_logic_test=args.official_logic_test,
            cancel_requested=lambda:cancelled[0],cancel_after_s=args.cancel_after)
    finally:
        for s,handler in old.items():signal.signal(s,handler)
    print(json.dumps(summary,indent=2))
    return 0 if summary['result']=='COMPLETED' else 2


if __name__=='__main__': raise SystemExit(main())
