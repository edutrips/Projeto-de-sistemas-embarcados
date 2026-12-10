#!/usr/bin/env python3
"""Independent offline checks of Q2-03 logs. No estimates fed back to autonomy."""
import argparse,hashlib,json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))


def load(path):return json.loads(path.read_text())
def jsonl(path):return [json.loads(line) for line in path.read_text().splitlines()]
def norm(v):return math.sqrt(sum(x*x for x in v))
def vector(v):return tuple(v[k] for k in ('x','y','z'))


def proxy_clearance(point,vehicle,heading):
    # Explicit independent level-pose reference using simulator truth, never tracking.
    dx,dy,dz=[a-b for a,b in zip(point,vehicle)]
    body=(math.cos(heading)*dx+math.sin(heading)*dy,math.sin(heading)*dx-math.cos(heading)*dy,dz)
    q=[abs(v-c)-extent for v,c,extent in zip(body,(0,0,.025),(.36,.36,.275))]
    return norm([max(0,x) for x in q])+min(max(q),0)-.25


def analyze(directory):
    summary=load(directory/'summary.json');rows=jsonl(directory/'mission.jsonl');truth=jsonl(directory/'reference_truth.jsonl')
    references={r['timestamp_s']:r for r in truth}
    cfg=summary['parameters'];profile=cfg['profile'];visits=[]
    assertions=[];failures=[]
    def require(condition,description):
        if not condition:failures.append(description)
        assertions.append(dict(check=description,passed=bool(condition)))
    require(len(summary['visited_ids'])==len(set(summary['visited_ids'])),'persistent identities never completed twice')
    physical_ids=[]
    max_reference_speed=max_reference_acceleration=max_reference_step=0.
    max_actual_speed=0.
    for row in rows:
        if row['reference'] is not None:
            r=row['reference']['trajectory']
            max_reference_speed=max(max_reference_speed,norm(vector(r['velocity'])))
            max_reference_acceleration=max(max_reference_acceleration,norm(vector(r['acceleration'])))
            observed=row['telemetry']['position']['value']
            if observed: max_reference_step=max(max_reference_step,norm([a-b for a,b in zip(vector(r['position']),vector(observed))]))
        if row['telemetry'] and row['telemetry']['velocity']['value']:
            max_actual_speed=max(max_actual_speed,norm(vector(row['telemetry']['velocity']['value'])))
    require(max_reference_speed<=cfg['control']['max_speed_mps']+1e-9,'reference speed saturation')
    require(max_reference_acceleration<=cfg['control']['max_acceleration_mps2']+1e-9,'reference acceleration saturation')
    require(max_reference_step<=cfg['control']['max_step_m']+1e-9,'reference displacement bound')
    for visit in summary['visits']:
        start,end=visit['start_s'],visit['end_s'];identity=visit['identity']
        interval=[r for r in rows if start<=r['timestamp_s']<=end]
        camera=[r for r in interval if r['observations'] is not None]
        stamps=[r['observations']['image_stamp_s'] for r in camera]
        require(bool(camera),'visit has camera observations')
        require(bool(stamps) and stamps[0]==start and stamps[-1]==end,'hold endpoints equal independent camera timestamps')
        require(end-start>=profile['hold_s'],'continuous source duration meets profile')
        require(all(b>a for a,b in zip(stamps,stamps[1:])),'strictly new images during hold')
        require(all(b-a<=cfg['tracking']['max_gap_s']+1e-9 for a,b in zip(stamps,stamps[1:])),'camera sample gaps within frozen bound')
        require(all(r['telemetry_valid'] for r in interval),'telemetry valid throughout completed interval')
        actual_clearances=[];positions=[];physical=[]
        for row in camera:
            frame=row['observations'];stamp=frame['image_stamp_s']
            tr=next(t for t in row['tracks'] if t['identity']==identity)
            observation=next(o for o in frame['observations'] if o['detection_id']==tr['detection_id'])
            band=observation['clearance_proxy_interval_m']
            require(frame['valid_frame'] and observation['valid'],'valid frame and observation in completed interval')
            require(row['target_id']==identity and tr['state']=='SELECTED','same selected identity throughout hold')
            require(band is not None and (profile['clearance_min_m']<band[0] if profile['name']=='official' else profile['clearance_min_m']<=band[0]) and band[0]<=band[1]<=profile['clearance_max_m'],'entire interval inside authorized band')
            require(row['telemetry']['source_timestamp']['clock_id']==row['clock_id'],'telemetry clock domain matches mission')
            require(0<=row['timestamp_s']-row['telemetry']['source_timestamp']['seconds']<=cfg['limits']['telemetry_max_age_s']+1e-9,'fresh telemetry source')
            require(norm(vector(row['telemetry']['velocity']['value']))<=cfg['control']['hover_speed_mps']+1e-9,'hover observed speed within tolerance')
            reference=references[stamp]
            candidates=[t for t in reference['targets'] if t['color']==visit['color']]
            nearest=min(candidates,key=lambda t:norm([a-b for a,b in zip(t['position_local_m'],tr['position_local_m'])]))
            physical.append(nearest['reference_id'])
            positions.append(norm([a-b for a,b in zip(nearest['position_local_m'],tr['position_local_m'])]))
            vehicle=vector(reference['state']['position'])
            actual=proxy_clearance(nearest['position_local_m'],vehicle,reference['heading_rad'])
            actual_clearances.append(actual)
            if not summary['official_logic_fixture']:
                require(band[0]<=actual<=band[1],'independent reference proxy inside estimated interval')
                require(profile['clearance_min_m']<=actual<=profile['clearance_max_m'],'independent proxy inside development band')
        require(len(set(physical))==1,'same independent physical target throughout visit')
        physical_ids.append(physical[0])
        visits.append(dict(identity=identity,reference_id=physical[0],continuous_s=end-start,source_sample_count=len(camera),
            maximum_sample_gap_s=max((b-a for a,b in zip(stamps,stamps[1:])),default=None),
            minimum_actual_proxy_clearance_m=min(actual_clearances),maximum_actual_proxy_clearance_m=max(actual_clearances),
            maximum_observed_local_position_error_m=max(positions),full_external_envelope_validated=False))
    require(len(physical_ids)==len(set(physical_ids)),'independent physical targets never double-counted')
    # Repeated cached images between camera arrivals grant zero additional time.
    for a,b in zip(rows,rows[1:]):
        if a['state']==b['state']=='HOLD' and b['observations'] is None:
            require(b['hover_s']<=a['hover_s']+1e-9,'control-only tick adds no hover credit')
    return dict(scenario=directory.name,result=summary['result'],profile=summary['profile'],duration_s=summary['duration_s'],
        checked_conditions=len(assertions),failures=failures,passed=not failures,visits=visits,
        max_reference_speed_mps=max_reference_speed,max_reference_acceleration_mps2=max_reference_acceleration,
        max_reference_step_m=max_reference_step,max_observed_plant_speed_mps=max_actual_speed,
        physical_target_ids=physical_ids,fault_reasons=summary['failures'],
        final_landed=summary['landing_confirmed'],final_disarmed=summary['final_disarmed'],
        official_logic_fixture=summary['official_logic_fixture'],academic_q2_pass=False,
        obstacle_avoidance_certified=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--evidence',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--runs-dir',default='final_runs');args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    results={}
    for path in sorted((args.evidence/args.runs_dir).iterdir()):
        if path.is_dir():results[path.name]=analyze(path)
    expected=dict(single='COMPLETED',three='COMPLETED',same_color='COMPLETED',no_targets='FAILED',approach_loss='COMPLETED',hold_loss='COMPLETED',
                  telemetry_loss='FAILED',duplicate_visit='FAILED',cancel='ABORTED',controller_failure='FAILED',energy_low='FAILED',
                  ambiguous_identity='FAILED',retreat_unverified='FAILED',non_target_color='COMPLETED',blocked_path='FAILED',moving_target='COMPLETED',
                  development_60='COMPLETED',official_logic='COMPLETED',official_blocked='FAILED')
    for name,state in expected.items():
        if name not in results or results[name]['result']!=state:raise ValueError('unexpected scenario result: '+name)
    previous=load(args.evidence/'previous_evidence.sha256.json')
    modified=[p for p,h in previous.items() if not Path(p).is_file() or hashlib.sha256(Path(p).read_bytes()).hexdigest()!=h]
    consolidated=dict(verdict='PASS_FSM' if all(r['passed'] for r in results.values()) and not modified else 'FAIL',
        scenarios=results,previous_evidence_modified=modified,previous_evidence_count=len(previous),
        evidence='accelerated closed-loop kinematic tests; no Gazebo/PX4 flight',
        source_clock='mission-kinematic, ManualClock of plant, seconds; never wall time or frame count',
        official_geometry_and_flight_validated=False,
        official_logic_limitation='Synthetic certified-clearance flag and artificial reported range test only interval/FSM timing. Actual proxy remains conservative stand-off; no 5 cm validation.',
        clearance_reference_limitation='Independent level-pose AABB proxy for controlled laboratory, not complete X500/Mini external envelope.',
        observed_speed_limitation='References are saturated; actual plant response is separately measured and may exceed reference speed due to position feed-forward. No physical flight dynamic limit claim.')
    (args.output/'analysis.json').write_text(json.dumps(consolidated,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    path=args.evidence/args.runs_dir/'development_60';rows=jsonl(path/'mission.jsonl');truth=jsonl(path/'reference_truth.jsonl')
    fig=plt.figure(figsize=(11,8));xy=fig.add_subplot(221);xyz=fig.add_subplot(222,projection='3d');hold=fig.add_subplot(223);speed=fig.add_subplot(224)
    observed=[r for r in rows if r['telemetry'] and r['telemetry']['position']['value']]
    p=[vector(r['telemetry']['position']['value']) for r in observed]
    xy.plot([v[0] for v in p],[v[1] for v in p],label='posição observada');xy.axis('equal');xy.set(xlabel='North local (m)',ylabel='East local (m)',title='Trajetória cinemática XY')
    xyz.plot([v[0] for v in p],[v[1] for v in p],[v[2] for v in p]);xyz.set(xlabel='North (m)',ylabel='East (m)',zlabel='Z relativo (m)',title='Trajetória 3D')
    targets={t['reference_id']:t for tr in truth for t in tr['targets']}
    for name,target in targets.items():
        x,y,z=target['position_local_m'];xy.scatter([x],[y],label=name+' '+target['color']);xyz.scatter([x],[y],[z])
    xy.legend(fontsize=7)
    for visit in load(path/'summary.json')['visits']:
        matching=[r for r in rows if r['target_id']==visit['identity'] and r['state']=='HOLD']
        hold.plot([r['timestamp_s'] for r in matching],[r['hover_s'] for r in matching],label=visit['color'])
    hold.axhline(60,linestyle='--',color='black');hold.set(xlabel='Tempo lógico do simulador (s)',ylabel='Permanência contínua válida (s)',title='Perfil desenvolvimento — 3 × 60 s');hold.legend()
    speed.plot([r['timestamp_s'] for r in observed],[norm(vector(r['telemetry']['velocity']['value'])) for r in observed],label='rapidez observada')
    speed.axhline(.08,color='gray',linestyle='--',label='limite durante HOLD');speed.set(xlabel='Tempo lógico (s)',ylabel='m/s',title='Resposta da planta, separada da referência');speed.legend(fontsize=7)
    for ax in (xy,hold,speed):ax.grid(alpha=.25)
    fig.suptitle('Q2-03 — evidência cinemática; sem voo Gazebo e sem certificação de 5 cm')
    fig.tight_layout();fig.savefig(args.output/'trajectory_and_hold.png',dpi=150);plt.close(fig)
    # Representative recovery: actual invalidation and a NEW full interval.
    path=args.evidence/args.runs_dir/'hold_loss';rows=jsonl(path/'mission.jsonl');fig,ax=plt.subplots(figsize=(10,3.5))
    ax.plot([r['timestamp_s'] for r in rows],[r['hover_s'] for r in rows],label='tempo contínuo válido')
    events=load(path/'transitions.json')
    for event in events:
        if event['category'] in ('hold_reset','brake'):ax.axvline(event['timestamp_s'],color='orange',alpha=.5)
    ax.axhline(5,color='gray',linestyle='--');ax.set(xlabel='Tempo lógico do simulador (s)',ylabel='Permanência (s)',title='Perda visual em HOLD: reinício sem soma de intervalos');ax.grid(alpha=.25);ax.legend()
    fig.tight_layout();fig.savefig(args.output/'hold_loss_recovery.png',dpi=150);plt.close(fig)
    print(json.dumps(dict(verdict=consolidated['verdict'],scenarios=len(results),failed_checks={k:v['failures'] for k,v in results.items() if v['failures']},previous_evidence_modified=modified),indent=2))
    return 0 if consolidated['verdict']=='PASS_FSM' else 2


if __name__=='__main__':raise SystemExit(main())
