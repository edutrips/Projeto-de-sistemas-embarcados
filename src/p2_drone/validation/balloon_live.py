"""Independent OFFLINE SITL evidence evaluation; never imported by autonomy."""
import bisect,json,math
from pathlib import Path
from .q2_reference import decode_pose,rotate,multiply
from .balloon_metrics import quaternion_matrix,collision_clearance


def lines(path):return [json.loads(s) for s in Path(path).read_text().splitlines()]


def audit_flight(attempt,reference,geometry,output):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    attempt,output=Path(attempt),Path(output);output.mkdir(parents=True,exist_ok=False)
    s=json.loads((attempt/'summary.json').read_text());cfg=json.loads((attempt/'effective_config.json').read_text())['mission']
    rows=lines(attempt/'mission.jsonl');frames=lines(attempt/'perception.jsonl');truth=lines(reference)
    geom=json.loads(Path(geometry).read_text());times=[r['sim_s'] for r in truth]
    packet_rows=[r for r in rows if r.get('observations')]
    source=[r['observations']['image_stamp_s'] for r in packet_rows]
    nearest=[];geometric=[];temporal_errors=[]
    def reference_at(t,color):
        j=bisect.bisect_left(times,t);j=min(range(max(0,j-1),min(len(times),j+1)),key=lambda i:abs(times[i]-t))
        item=truth[j];poses={p['name']:p for p in item['raw']['pose']}
        model_p,model_q=decode_pose(poses['x500_0']);base_p,base_q=decode_pose(poses['base_link'])
        body=np.array(model_p)+np.array(rotate(model_q,base_p));q=multiply(model_q,base_q)
        target_id={'red':'red_01','green':'green_01','blue':'blue_01'}[color]
        target,_=decode_pose(poses[target_id]);relative=quaternion_matrix(q).T@(np.array(target)-body)
        radius=next(b['radius_m'] for b in geom['balloons'] if b['id']==target_id)
        lo=np.array([-.36,-.36,-.25]);hi=np.array([.36,.36,.30]);v=np.abs(relative-(hi+lo)/2)-(hi-lo)/2
        proxy=float(np.linalg.norm(np.maximum(v,0))+min(float(np.max(v)),0)-radius)
        return dict(physical_id=target_id,clearance_proxy_m=proxy,collision_and_rotor_proxy_m=collision_clearance(relative,radius,geom),
                    center_body_m=relative.tolist(),body_world_m=body.tolist(),time_skew_s=abs(times[j]-t))
    for r in packet_rows:
        identity=r.get('target_id')
        track=next((t for t in r['tracks'] if t['identity']==identity),None)
        if track is None:continue
        obs=next((o for o in r['observations']['observations'] if o['detection_id']==track.get('detection_id')),None)
        if obs is None or not obs['valid']:continue
        independent=reference_at(r['observations']['image_stamp_s'],track['color'])
        geometric.append(dict(sim_s=r['observations']['image_stamp_s'],state=r['state'],identity=identity,color=track['color'],
            estimate_m=obs['clearance_proxy_m'],band=obs['clearance_proxy_interval_m'],independent=independent,
            position_error_m=float(np.linalg.norm(np.array(obs['position_body_flu_m'])-independent['center_body_m']))))
        temporal_errors.append(independent['time_skew_s'])
    # Independently check all physical targets at every sampled truth pose,
    # including periods without a selected observation. Never feed this back.
    all_target_geometry=[]
    for item in truth:
        if not rows or not rows[0]['sim_s']<=item['sim_s']<=rows[-1]['sim_s']:continue
        poses={p['name']:p for p in item['raw']['pose']}
        model_p,model_q=decode_pose(poses['x500_0']);base_p,base_q=decode_pose(poses['base_link'])
        body=np.array(model_p)+np.array(rotate(model_q,base_p));q=multiply(model_q,base_q)
        for target in geom['balloons']:
            target_p,_=decode_pose(poses[target['id']]);relative=quaternion_matrix(q).T@(np.array(target_p)-body)
            clearance=collision_clearance(relative,target['radius_m'],geom)
            all_target_geometry.append(dict(sim_s=item['sim_s'],physical_id=target['id'],collision_rotor_proxy_m=clearance))
    checks=dict(executed=bool(rows),completed=s['result']=='COMPLETED',no_execution_error=s['execution_error'] is None,
                requested_targets=len(s['visits'])==cfg['target_count'],final_landed=s['final_landed'] is True,
                final_disarmed=s['final_disarmed'] is True,real_camera=bool(frames) and len(packet_rows)>20,
                new_frames=all(b>a for a,b in zip(source,source[1:])),source_time_domain=all(r['clock_id']=='gazebo-q2' for r in rows),
                no_pose_failure=not s['pose_failure'],reference_available=bool(geometric),
                sampled_reference_separation=bool(geometric) and min(g['independent']['collision_and_rotor_proxy_m'] for g in geometric)>0,
                reference_sample_skew=bool(temporal_errors) and max(temporal_errors)<=.055,
                heartbeat=s['heartbeat_frequency_hz'] is not None and 19<=s['heartbeat_frequency_hz']<=21 and s['maximum_heartbeat_gap_s']<=.25)
    checks['all_targets_sampled_separation']=bool(all_target_geometry) and min(g['collision_rotor_proxy_m'] for g in all_target_geometry)>0
    visits=[]
    for visit in s['visits']:
        start,end=visit['start_s'],visit['end_s'];identity=visit['identity']
        hold_rows=[r for r in packet_rows if r['state'] in ('HOLD','RETREAT') and start-1e-8<=r['observations']['image_stamp_s']<=end+1e-8]
        stamps=[r['observations']['image_stamp_s'] for r in hold_rows]
        all_ticks=[r for r in rows if start<=r['sim_s']<=end]
        bands=[];speeds=[];selected=[]
        for r in hold_rows:
            tr=next((t for t in r['tracks'] if t['identity']==identity),None)
            o=next((o for o in r['observations']['observations'] if tr and o['detection_id']==tr['detection_id']),None)
            bands.append(bool(o and o['valid'] and o['clearance_proxy_interval_m'] and cfg['profile']['clearance_min_m']<=o['clearance_proxy_interval_m'][0]<=o['clearance_proxy_interval_m'][1]<=cfg['profile']['clearance_max_m']))
            v=r['telemetry']['velocity']['value'];speeds.append(math.sqrt(sum(v[k]**2 for k in 'xyz')))
            selected.append(r['target_id']==identity and tr is not None and tr['state']=='SELECTED')
        valid_checks=dict(duration=end-start>=cfg['profile']['hold_s'],reported_matches=abs(end-start-visit['continuous_hold_s'])<1e-7,
            full_interval=bool(stamps) and abs(stamps[0]-start)<1e-7 and abs(stamps[-1]-end)<1e-7,
            continuous_new_frames=all(0<b-a<=cfg['tracking']['max_gap_s']+1e-8 for a,b in zip(stamps,stamps[1:])),
            telemetry_valid=bool(all_ticks) and all(r['telemetry_valid'] for r in all_ticks),
            clock_valid=bool(all_ticks) and all(r.get('clock_problem') is None for r in all_ticks),
            band=bool(bands) and all(bands),identity=bool(selected) and all(selected),
            hover_speed=bool(speeds) and max(speeds)<=cfg['control']['hover_speed_mps'])
        g=[v for v in geometric if v['identity']==identity and start<=v['sim_s']<=end]
        physical_ids=sorted(set(v['independent']['physical_id'] for v in g))
        valid_checks['physical_identity']=len(physical_ids)==1
        visits.append(dict(**visit,independent_duration_s=end-start,checks=valid_checks,
            physical_ids=physical_ids,maximum_hover_speed_mps=max(speeds,default=None),
            minimum_reference_collision_proxy_m=min((v['independent']['collision_and_rotor_proxy_m'] for v in g),default=None)))
    physical=[v['physical_ids'][0] for v in visits if len(v['physical_ids'])==1]
    checks['independent_visits']=len(visits)==cfg['target_count'] and all(all(v['checks'].values()) for v in visits)
    checks['no_duplicate_physical_targets']=len(physical)==len(set(physical))
    resets=[e for e in s['events'] if e['category']=='hold_reset']
    errors=[g['estimate_m']-g['independent']['clearance_proxy_m'] for g in geometric]
    result=dict(verdict='PASS_SINGLE_TARGET_SITL' if all(checks.values()) and cfg['target_count']==1 else 'PASS_MULTI_TARGET_SITL' if all(checks.values()) else 'NOT_ACCEPTED',
        checks=checks,visits=visits,hold_resets=resets,total_hold_s=sum(v['independent_duration_s'] for v in visits),
        minimum_estimated_proxy_m=min((g['estimate_m'] for g in geometric),default=None),
        minimum_reference_collision_proxy_m=min((g['independent']['collision_and_rotor_proxy_m'] for g in geometric),default=None),
        matching_proxy_error_m=dict(mae=float(np.mean(np.abs(errors))) if errors else None,max_abs=max(map(abs,errors),default=None)),
        duration_host_s=s['duration_host_s'],duration_sim_s=s['duration_sim_s'],
        simulation_time_scale=s['duration_sim_s']/s['duration_host_s'] if s['duration_sim_s'] is not None else None,
        reference_time_skew_max_s=max(temporal_errors,default=None),clock_domain='Gazebo Clock.sim; new image capture timestamps',
        collision_observed=any(g['independent']['collision_and_rotor_proxy_m']<=0 for g in geometric),
        all_target_minimum_collision_rotor_proxy_m=min((v['collision_rotor_proxy_m'] for v in all_target_geometry),default=None),
        all_target_reference_samples=len(all_target_geometry),
        reference_type='oriented collision-box union plus swept rotor cylinders; separate matching AABB for estimator errors; NOT complete external envelope',
        limitations=['20Hz requested, actual source rate/gaps in reference raw. Closest sample up to55ms skew; motion between samples not certified.',
            'No contact sensor and no complete external mesh envelope. Positive sampled proxy does not certify absence of contact.',
            'No official5cm acceptance or physical validation. Full uncertainty not certified.'],
        precontact_vertical_velocity_mps=s['backend']['precontact_vertical_velocity_mps'],
        precontact_limitation='Last estimator sample preceding land-detector contact rising edge, not independent physical impact velocity',
        quantitative=s)
    (output/'analysis.json').write_text(json.dumps(result,indent=2)+'\n')
    with (output/'independent_geometry.jsonl').open('x') as f:
        for g in geometric:f.write(json.dumps(g)+'\n')
    with (output/'all_target_geometry.jsonl').open('x') as f:
        for g in all_target_geometry:f.write(json.dumps(g)+'\n')
    pos=[r['telemetry']['position']['value'] for r in rows if r.get('telemetry') and r['telemetry']['position']['value']]
    time_values=[r['sim_s'] for r in rows if r.get('telemetry') and r['telemetry']['position']['value']]
    if pos:
        xyz=np.array([[p[k] for k in 'xyz'] for p in pos]);t=np.array(time_values)-time_values[0]
        fig=plt.figure(figsize=(12,5));a=fig.add_subplot(121);a.plot(xyz[:,0],xyz[:,1]);a.set(xlabel='North relative (m)',ylabel='East relative (m)',title='Observed estimator NEU trajectory');a.axis('equal');a.grid()
        a=fig.add_subplot(122,projection='3d');a.plot(*xyz.T);a.set(xlabel='North (m)',ylabel='East (m)',zlabel='Z up, initial pose datum (m)');fig.tight_layout();fig.savefig(output/'trajectory_xy_3d.png');plt.close(fig)
        fig,axes=plt.subplots(3,1,figsize=(12,10),sharex=True)
        for i,k in enumerate('xyz'):axes[0].plot(t,xyz[:,i],label=k)
        axes[0].set_ylabel('Observed NEU position (m)');axes[0].legend()
        if geometric:
            gt=np.array([g['sim_s'] for g in geometric])-time_values[0];est=np.array([g['estimate_m'] for g in geometric]);band=np.array([g['band'] for g in geometric]);ref=np.array([g['independent']['collision_and_rotor_proxy_m'] for g in geometric]);axes[1].plot(gt,est,label='Estimated AABB proxy');axes[1].plot(gt,ref,label='Independent collision/rotor proxy');axes[1].fill_between(gt,band[:,0],band[:,1],alpha=.25,label='Engineering interval');axes[1].set_ylabel('Clearance PROXY (m)');axes[1].legend()
        axes[2].plot([r['sim_s']-time_values[0] for r in rows],[r.get('hover_s',0) for r in rows]);axes[2].set(ylabel='Continuous valid hold (s)',xlabel='Gazebo simulation elapsed (s)')
        for ax in axes:ax.grid()
        fig.tight_layout();fig.savefig(output/'position_clearance_holds.png');plt.close(fig)
        fig,axes=plt.subplots(4,1,figsize=(12,11),sharex=True)
        tick=np.array([r['sim_s'] for r in rows])-time_values[0]
        states=list(dict.fromkeys(r['state'] for r in rows));axes[0].step(tick,[states.index(r['state']) for r in rows],where='post');axes[0].set_yticks(range(len(states)),states,fontsize=7)
        axes[1].plot(tick,[math.sqrt(sum(r['telemetry']['velocity']['value'][k]**2 for k in 'xyz')) if r.get('telemetry') and r['telemetry']['velocity']['value'] else np.nan for r in rows]);axes[1].set_ylabel('Observed speed (m/s)')
        axes[2].plot([r['sim_s']-time_values[0] for r in packet_rows],[r['sim_s']-r['observations']['image_stamp_s'] for r in packet_rows]);axes[2].set_ylabel('Capture age, sim (s)')
        if geometric:axes[3].plot(gt,errors);axes[3].set_ylabel('Estimate - matching AABB (m)')
        axes[3].set_xlabel('Gazebo simulation elapsed (s)')
        for ax in axes:ax.grid()
        fig.tight_layout();fig.savefig(output/'states_velocity_age_error.png');plt.close(fig)
    return result
