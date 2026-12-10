#!/usr/bin/env python3
"""Offline independent evaluation of Q2-02 static experiment evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import numpy as np
from p2_drone.validation.balloon_metrics import target_reference,quaternion_matrix,verify_static_bracket,stamp_seconds,error_statistics,camera_pose


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    root=args.evidence
    def read(path): return json.loads(path.read_text())
    plan=read(root/'lab_holdout/plan.json')
    cases=[('live01',root/'live01',root/'reference_initial.json',root/'reference_live_end.json',['red_01','green_01','blue_01'],'static_live')]
    experiments=sorted(root.glob('lab_holdout*'))
    for lab in experiments:
        for name,_ in read(lab/'plan.json')['cases']:
            if not (lab/(name+'_after.json')).exists(): continue
            cases.append((name,lab/name,lab/(name+'_before.json'),lab/(name+'_after.json'),[] if name=='no_target' else ['red_01'],'holdout'))
    results=[];pairs=[]
    for name,directory,before_path,after_path,identities,split in cases:
        before,after=read(before_path),read(after_path)
        verify_static_bracket(before,after)
        start,end=stamp_seconds(before),stamp_seconds(after)
        truths={identity:target_reference(before,identity) for identity in identities}
        frames=[json.loads(line) for line in (directory/'observations.jsonl').read_text().splitlines()]
        summary=read(directory/'summary.json')
        if summary['config_sha256']!=plan['config_sha256']: raise ValueError('configuration differs from frozen holdout plan')
        counts=dict(frames=len(frames),valid_observations=0,invalid_observations=0,invalid_frames=0,
                    timestamp_unmatched=0,ambiguous_color=0,missing_expected=0,unexpected_candidates=0)
        case_pairs=[]
        for frame in frames:
            t=frame['image_stamp_s']
            if t is None or not start<=t<=end:
                counts['timestamp_unmatched']+=1
                continue
            if not frame['valid_frame']:
                counts['invalid_frames']+=1
                continue
            counts['valid_observations']+=sum(o['valid'] for o in frame['observations'])
            counts['invalid_observations']+=sum(not o['valid'] for o in frame['observations'])
            for identity,truth in truths.items():
                color=identity.split('_')[0]
                candidates=[o for o in frame['observations'] if o['color']==color]
                if len(candidates)>1:
                    counts['ambiguous_color']+=1
                    continue
                if not candidates:
                    counts['missing_expected']+=1
                    continue
                obs=candidates[0]
                if not obs['valid']:
                    if any(obs[k] is not None for k in ('position_optical_m','camera_center_distance_m','clearance_proxy_m')):
                        raise ValueError('invalid observation contains geometry')
                    continue
                est=np.array(obs['position_optical_m']);actual=np.array(truth['position_optical_m'])
                delta=est-actual
                body_error=np.linalg.norm(np.array(obs['position_body_flu_m'])-truth['position_body_flu_m'])
                low,high=obs['center_distance_interval_m']
                row=dict(case=name,split=split,stamp_s=t,reference_identity=identity,detection_id=obs['detection_id'],
                    actual_center_distance_m=truth['center_distance_m'],actual_optical_m=actual.tolist(),estimated_optical_m=est.tolist(),
                    depth_error_m=float(delta[2]),lateral_error_m=float(delta[0]),vertical_error_m=float(delta[1]),
                    distance_error_m=obs['camera_center_distance_m']-truth['center_distance_m'],
                    position_error_m=float(np.linalg.norm(delta)),body_position_error_m=float(body_error),
                    uncertainty_interval_covers_reference=low<=truth['center_distance_m']<=high,
                    reference_collision_proxy_clearance_m=truth['collision_proxy_clearance_m'],
                    estimated_aabb_clearance_proxy_m=obs['clearance_proxy_m'],
                    proxy_model_difference_m=obs['clearance_proxy_m']-truth['collision_proxy_clearance_m'])
                case_pairs.append(row)
            expected_colors={i.split('_')[0] for i in identities}
            counts['unexpected_candidates']+=sum(o['color'] not in expected_colors for o in frame['observations'])
        pairs.extend(case_pairs)
        metrics={key:error_statistics([p[key] for p in case_pairs]) for key in ('depth_error_m','distance_error_m','lateral_error_m','vertical_error_m','position_error_m','body_position_error_m','proxy_model_difference_m')}
        results.append(dict(case=name,split=split,counts=counts,reference_interval_s=[start,end],reference=truths,
                            temporal_matching='source image timestamp enclosed by two independently sampled static poses; stability <=1 micrometer',
                            metrics=metrics,summary=summary))
    holdout=[p for p in pairs if p['split']=='holdout']
    aggregate={key:error_statistics([p[key] for p in holdout]) for key in ('depth_error_m','distance_error_m','lateral_error_m','vertical_error_m','position_error_m','body_position_error_m','proxy_model_difference_m')}
    restored=read(root/'lab_holdout/restored_reference.json')
    original=read(root/'lab_holdout/original_reference.json')
    verify_static_bracket(original,restored)
    restorations=[]
    for experiment in experiments:
        verify_static_bracket(read(experiment/'original_reference.json'),read(experiment/'restored_reference.json'))
        restorations.append(dict(experiment=experiment.name,**read(experiment/'restoration.json')))
    # Separately verify effective extrinsics against source geometry, never feed truth to detector.
    origin,rotation=camera_pose(original)
    rb=quaternion_matrix(original['body_orientation_world_xyzw'])
    cfg=read(root/'live01/config.json')
    transform_error=float(np.max(abs(rb.T@rotation-np.array(cfg['rotation_body_optical']))))
    translation_error=float(np.linalg.norm(np.array(original['camera_translation_body_flu_m'])-cfg['camera_translation_body_m']))
    old=read(root/'previous_evidence.sha256.json')
    # Manifest structure is path -> SHA256; relative paths are repository relative.
    if 'files' in old: old=old['files']
    preserved=[]
    for path,expected in old.items():
        p=Path(path)
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=expected: preserved.append(path)
    analysis=dict(cases=results,holdout_metrics=aggregate,matched_holdout_observations=len(holdout),
        pose_count=len({p['case'] for p in holdout}),
        repeated_static_samples_limitation='Frames at a pose are correlated, often pixel-identical; sample count is not independent pose coverage or statistical confidence.',
        uncertainty_interval_coverage=sum(p['uncertainty_interval_covers_reference'] for p in holdout)/len(holdout) if holdout else None,
        clearance_mae_m=None,clearance_max_error_m=None,clearance_reference_certified=False,
        clearance_limitation='Only oriented collision boxes plus swept rotor cylinders available as independent proxy; not full outer visual mesh/camera/motor envelope. Proxy model difference is NOT full-surface estimation error. No 0..5 cm certification.',
        extrinsic_rotation_max_error=transform_error,extrinsic_translation_error_m=translation_error,
        scene_restored=all(item['restored'] for item in restorations),scene_restorations=restorations,
        previous_evidence_modified=preserved,development_set='synthetic fixtures + five archived Q2-01 PNGs; no fit on lab holdout',
        config_sha256=plan['config_sha256'],commands_to_aircraft=0)
    (args.output/'analysis.json').write_text(json.dumps(analysis,indent=2,allow_nan=False)+'\n')
    with (args.output/'matched_observations.jsonl').open('x') as out:
        for pair in pairs: out.write(json.dumps(pair,allow_nan=False)+'\n')
    live_summary=read(root/'live01/summary.json')
    analysis['live_observation_wall_seconds']=live_summary['observation_wall_seconds']
    analysis['stream_fault_test']=read(root/'interruption/summary.json')
    analysis['stream_recovery_test']=read(root/'recovery/summary.json')
    (args.output/'analysis.json').write_text(json.dumps(analysis,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(10,7))
    for ax,key,label in zip(axes.flat,['depth_error_m','distance_error_m','lateral_error_m','vertical_error_m'],['Profundidade óptica Z','Distância euclidiana','Lateral óptica X','Vertical óptica Y (baixo positivo)']):
        for case in results:
            if case['split']!='holdout': continue
            rows=[p for p in holdout if p['case']==case['case']]
            if rows: ax.scatter([p['actual_center_distance_m'] for p in rows],[p[key] for p in rows],s=14,label=case['case'],alpha=.5)
        ax.axhline(0,color='gray',linewidth=.8);ax.set_xlabel('Distância câmera–centro real (m)');ax.set_ylabel('Estimativa − referência (m)');ax.set_title(label);ax.grid(alpha=.25)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='lower center',ncol=4,fontsize=8)
    fig.suptitle('Q2-02 holdout estático Gazebo — amostras correlacionadas por pose')
    fig.tight_layout(rect=[0,.08,1,.95]);fig.savefig(args.output/'errors_by_distance.png',dpi=160);plt.close(fig)
    print(json.dumps({k:v for k,v in analysis.items() if k!='cases'},indent=2))


if __name__=='__main__': main()
