#!/usr/bin/env python3
"""Independent offline live evidence audit, not imported by control."""
import argparse,json,sys,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))

def readlines(p):return [json.loads(s) for s in p.read_text().splitlines()]

def analyze_passive(source):
    s=json.loads((source/'summary.json').read_text());rows=readlines(source/'mission.jsonl');frames=readlines(source/'perception.jsonl')
    packets=[r['packet'] for r in rows if r.get('packet')]
    stamps=[r['timestamp']['seconds'] for r in packets]
    ids=[tuple((t['identity'],t['color']) for t in r['tracks']) for r in rows if r['tracks']]
    valid_detection_count=sum(sum(o['valid'] for o in f['observations']) for f in frames)
    checks=dict(duration=s['duration_host_s']>=30,no_execution_error=s['execution_error'] is None,
        zero_commands=not any(e['code']=='command_sent' for e in s['backend']['events']),zero_heartbeat=s['heartbeat_frequency_hz'] is None,
        landed_disarmed=s['final_landed'] and s['final_disarmed'],preflight=not s['backend']['current_readiness_reasons'],
        clock_valid=s['clock_valid'] and all(r['clock_valid'] for r in rows),
        clock_residual=s['px4_gazebo_clock_residual_s']['max']<=.04,
        offset_steps=s['xrce_offset_step_s']['max']<=.02,
        fresh_packets=all(0<=r['sim_s']-r['packet']['timestamp']['seconds']<=.25 for r in rows if r.get('packet')),
        unique_increasing_images=all(b>a for a,b in zip(stamps,stamps[1:])),
        source_preserved=all(abs(r['timestamp']['seconds']-r['frame']['image_stamp_s'])<1e-9 for r in packets),
        pose_interpolation=all(abs(r['pose']['timestamp']['seconds']-r['timestamp']['seconds'])<1e-9 for r in packets),
        pose_brackets=s['pose_bracket_s']['max']<=.10,
        stable_three_identities=bool(ids) and len(ids[-1])==3 and all(i==ids[-1] for i in ids),
        interruption_invalidated=s['image_interruption_invalidation_observed'] and any(not r['visual_fresh'] and not r['images_enabled'] for r in rows),
        recovered=rows[-1]['visual_fresh'],worker_healthy=s['worker_error'] is None,pose_healthy=s['pose_failure'] is None,
        enough_images=len(packets)>=300 and valid_detection_count>=900)
    return dict(verdict='PASS_INTEGRATION' if all(checks.values()) else 'BLOCKED',checks=checks,
        quantitative=s,valid_detection_count=valid_detection_count,associated_images=len(packets),
        timing_error='Observed reconstruction residual + offset drift + interpolation bracket recorded separately; 40ms engineering gate, not guaranteed measurement accuracy',
        heartbeat='No heartbeat emitted in passive IDLE by design; validate 20Hz during flight',
        limitations=['No flight dynamics validated by this gate','No general obstacle detector','Official clearance remains blocked'])


def analyze_recovery(source, minimum_duration=25, interruption=False):
    """Re-audit the operational window, keeping startup separate and visible."""
    s=json.loads((source/'summary.json').read_text()); rows=readlines(source/'mission.jsonl')
    frames=readlines(source/'perception.jsonl');ready=s.get('ready_host_s')
    operational_frames=[f for f in frames if ready is not None and f.get('received_monotonic_s',0)>=ready]
    packets=[r['packet'] for r in rows if r.get('packet')]
    source_stamps=[p['timestamp']['seconds'] for p in packets]
    telemetry=readlines(source/'telemetry.jsonl')
    received=[r['received_monotonic_s'] for r in telemetry if r['topic']=='position' and ready is not None and r['received_monotonic_s']>=ready]
    gaps=[b-a for a,b in zip(received,received[1:])]
    tracks=[tuple((t['identity'],t['color']) for t in r.get('tracks',[])) for r in rows if r.get('tracks')]
    checks=dict(duration=s['duration_host_s']>=minimum_duration,no_execution_error=s['execution_error'] is None,
        ready_acquired=ready is not None,zero_commands=not any(e['code']=='command_sent' for e in s['backend']['events']),
        zero_heartbeat=s['heartbeat_frequency_hz'] is None,landed_disarmed=s['final_landed'] is True and s['final_disarmed'] is True,
        preflight=not s['backend']['current_readiness_reasons'],backend_clock_healthy=s['backend']['failure'] is None,
        readiness_continuous=bool(rows) and all(r.get('readiness_reasons')==[] for r in rows),
        clock_valid=s['clock_valid'] and bool(rows) and all(r['clock_valid'] for r in rows),
        no_critical_operational_errors=not any(n for k,n in s['errors'].items() if k!='no_pose_bracket'),
        source_residual=s['px4_gazebo_clock_residual_s']['max'] is not None and s['px4_gazebo_clock_residual_s']['max']<=.04,
        telemetry_gaps=bool(gaps) and max(gaps)<=.15,
        fresh_packets=bool(packets) and all(0<=r['sim_s']-r['packet']['timestamp']['seconds']<=.25 for r in rows if r.get('packet')),
        increasing_frames=bool(source_stamps) and all(b>a for a,b in zip(source_stamps,source_stamps[1:])),
        capture_preserved=all(abs(p['timestamp']['seconds']-p['frame']['image_stamp_s'])<1e-9 for p in packets),
        valid_pose_associations=all(abs(p['pose']['timestamp']['seconds']-p['timestamp']['seconds'])<1e-9 for p in packets),
        pose_brackets=s['pose_bracket_s']['max'] is not None and s['pose_bracket_s']['max']<=.10,
        stable_three_targets=bool(tracks) and len(tracks[-1])==3 and all(t==tracks[-1] for t in tracks),
        worker_healthy=s['worker_error'] is None,pose_healthy=s['pose_failure'] is None,
        enough_packets=len(packets)>=minimum_duration*5,
        valid_operational_frames=bool(operational_frames) and all(f['valid_frame'] for f in operational_frames))
    if interruption:
        # Deliberately dropped acquisition may invalidate visual freshness, but
        # clock, telemetry and pose still have to remain operational.
        checks['interruption_invalidated']=s['image_interruption_invalidation_observed'] and any(not r['visual_fresh'] and not r['images_enabled'] for r in rows)
        checks['acquisition_recovered']=rows[-1]['visual_fresh'] and rows[-1]['images_enabled']
    return dict(verdict='PASS_INTEGRATION' if all(checks.values()) else 'BLOCKED',checks=checks,
        minimum_duration_host_s=minimum_duration,interruption_test=interruption,quantitative=s,
        operational_valid_frames=sum(f['valid_frame'] for f in operational_frames),associated_images=len(packets),
        maximum_operational_telemetry_gap_s=max(gaps,default=None),
        duration_host_s=s['duration_host_s'],duration_sim_s=s['duration_sim_s'],
        observed_sim_host_ratio=s['duration_sim_s']/s['duration_host_s'],
        clock_domain='shared Gazebo simulation epoch; host monotonic used independently for watchdogs',
        limitations=['No physical hardware or official clearance validation','Continuity is sampled; no guarantee between samples'])


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--attempt',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--reference',type=Path,help='Independent Gazebo pose stream, flight audit only')
    p.add_argument('--geometry',type=Path,help='Independent static reference/geometry JSON')
    p.add_argument('--runtime-recovery',action='store_true')
    p.add_argument('--minimum-duration',type=float,default=25)
    p.add_argument('--interruption',action='store_true')
    a=p.parse_args()
    if a.reference:
        if not a.geometry:p.error('--reference requires --geometry')
        from p2_drone.validation.balloon_live import audit_flight
        result=audit_flight(a.attempt,a.reference,a.geometry,a.output)
    else:
        result=analyze_recovery(a.attempt,a.minimum_duration,a.interruption) if a.runtime_recovery else analyze_passive(a.attempt)
        with a.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
    print(result['verdict']);print(result['checks'])
    return 0 if result['verdict'].startswith('PASS_') else 2

if __name__=='__main__':raise SystemExit(main())
