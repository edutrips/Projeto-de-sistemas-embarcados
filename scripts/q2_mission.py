#!/usr/bin/env python3
"""Q2 kinematic tests or guarded Docker PX4 SITL camera integration."""
from pathlib import Path
import argparse,json,sys,signal
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from p2_drone.balloon.config import load_config
from p2_drone.simulation.balloon_mission import run_scenario,SCENARIOS


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--backend',choices=['kinematic','px4'],default='kinematic')
    p.add_argument('--passive',action='store_true',help='PX4 integration only; no preparation or movement commands')
    p.add_argument('--duration',type=float,default=35,help='Passive host seconds')
    p.add_argument('--allow-sitl-flight',action='store_true')
    p.add_argument('--gate-a',type=Path,help='Accepted passive integration summary required before SITL flight')
    p.add_argument('--controlled-volume-verified',action='store_true',help='Attest separate geometry and retreat/landing corridor audit')
    p.add_argument('--drop-images-after',type=float,help='Controlled camera-acquisition interruption, host seconds')
    p.add_argument('--drop-images-duration',type=float,default=2)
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
    if args.backend=='px4':
        import os
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=str(Path(__file__).resolve().parents[1]/'configs/q2_fastdds.xml')
        if args.profile!='development' or args.official_logic_test:p.error('official PX4 flight remains blocked')
        if not args.passive:
            if not args.allow_sitl_flight or not args.controlled_volume_verified or not args.gate_a:
                p.error('flight requires SITL authorization, verified controlled volume and --gate-a')
            gate=json.loads(args.gate_a.read_text())
            if gate.get('verdict')!='PASS_INTEGRATION':p.error('Gate A not approved')
        from p2_drone.adapters.px4.balloon_runtime import LiveRuntime
        runtime=LiveRuntime(config,args.output,flight=not args.passive)
        summary=runtime.execute(duration=args.duration,cancel_after=args.cancel_after,
            drop_after=args.drop_images_after,drop_duration=args.drop_images_duration)
        print(json.dumps(summary,indent=2))
        return 0 if summary['result'] in ('COMPLETED','PASSIVE') and summary['execution_error'] is None else 2
    if args.passive or args.allow_sitl_flight or args.gate_a or args.controlled_volume_verified:
        p.error('PX4 integration options require --backend px4')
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
