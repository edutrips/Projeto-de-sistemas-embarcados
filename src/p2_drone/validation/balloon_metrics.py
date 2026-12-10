"""Independent reference geometry and statistics. Never imported by perception."""
import math
from .q2_reference import rotate


def quaternion_matrix(q):
    import numpy as np
    return np.column_stack([rotate(q,axis) for axis in np.eye(3)])


def rpy_matrix(rpy):
    import numpy as np
    r,p,y=rpy
    rx=np.array([[1,0,0],[0,math.cos(r),-math.sin(r)],[0,math.sin(r),math.cos(r)]])
    ry=np.array([[math.cos(p),0,math.sin(p)],[0,1,0],[-math.sin(p),0,math.cos(p)]])
    rz=np.array([[math.cos(y),-math.sin(y),0],[math.sin(y),math.cos(y),0],[0,0,1]])
    return rz@ry@rx


def camera_pose(reference):
    import numpy as np
    r_world_body=quaternion_matrix(reference['body_orientation_world_xyzw'])
    r_body_sensor=quaternion_matrix(reference['camera_rotation_body_xyzw'])
    r_sensor_optical=rpy_matrix(reference['optical_rotation_rpy_sensor_rad'])
    origin=np.array(reference['body_origin_world_m'])+r_world_body@reference['camera_translation_body_flu_m']
    return origin,r_world_body@r_body_sensor@r_sensor_optical


def target_reference(reference,identity):
    import numpy as np
    target=next(b for b in reference['balloons'] if b['id']==identity)
    camera,r_world_optical=camera_pose(reference)
    world=np.array(target['position_world_m'])
    optical=r_world_optical.T@(world-camera)
    body=quaternion_matrix(reference['body_orientation_world_xyzw']).T@(world-reference['body_origin_world_m'])
    return dict(identity=identity,position_optical_m=optical.tolist(),position_body_flu_m=body.tolist(),
                center_distance_m=float(np.linalg.norm(world-camera)),radius_m=target['radius_m'],
                collision_proxy_clearance_m=collision_clearance(body,target['radius_m'],reference),
                full_envelope_clearance_m=None,clearance_certified=False)


def collision_clearance(center_body,radius,reference):
    """Union of independent oriented collision boxes and swept finite rotor cylinders."""
    import numpy as np
    distances=[]
    center_body=np.asarray(center_body)
    for box in reference['drone_collision_boxes']:
        link=np.array(box['link_pose_body_flu'])
        collision=np.array(box['collision_pose_link'])
        rl=rpy_matrix(link[3:]);rc=rpy_matrix(collision[3:])
        local=(rl@rc).T@(center_body-link[:3]-rl@collision[:3])
        q=np.abs(local)-np.array(box['size_m'])/2
        sdf=np.linalg.norm(np.maximum(q,0))+min(float(np.max(q)),0)
        distances.append(float(sdf-radius))
    for rotor in reference['propeller_swept_discs']:
        local=center_body-rotor['center_body_flu_m']
        q=np.array([np.linalg.norm(local[:2])-rotor['swept_radius_m'],abs(local[2])-rotor['thickness_m']/2])
        sdf=np.linalg.norm(np.maximum(q,0))+min(float(np.max(q)),0)
        distances.append(float(sdf-radius))
    if not distances: raise ValueError('reference has no collision geometry')
    return min(distances)


def stamp_seconds(reference):
    import numpy as np
    return int(reference['stamp']['sec'])+int(reference['stamp'].get('nsec',0))*1e-9


def verify_static_bracket(before,after,tolerance_m=1e-6):
    import numpy as np
    if stamp_seconds(after)<=stamp_seconds(before): raise ValueError('non-increasing reference interval')
    for identity in [b['id'] for b in before['balloons']]:
        a=next(b for b in before['balloons'] if b['id']==identity)
        b=next(b for b in after['balloons'] if b['id']==identity)
        if np.linalg.norm(np.array(a['position_world_m'])-b['position_world_m'])>tolerance_m:
            raise ValueError('target moved during static bracket')
    if np.linalg.norm(np.array(before['body_origin_world_m'])-after['body_origin_world_m'])>tolerance_m:
        raise ValueError('camera body moved during static bracket')
    if np.linalg.norm(quaternion_matrix(before['body_orientation_world_xyzw'])-quaternion_matrix(after['body_orientation_world_xyzw']))>1e-6:
        raise ValueError('body rotated during static bracket')
    if np.linalg.norm(np.array(before['camera_translation_body_flu_m'])-after['camera_translation_body_flu_m'])>tolerance_m:
        raise ValueError('camera extrinsic changed')


def error_statistics(values):
    import numpy as np
    a=np.array(values,dtype=float)
    if not len(a): return dict(n=0,mae_m=None,rmse_m=None,max_abs_m=None,bias_m=None)
    return dict(n=len(a),mae_m=float(np.mean(abs(a))),rmse_m=float(np.sqrt(np.mean(a*a))),
                max_abs_m=float(np.max(abs(a))),bias_m=float(np.mean(a)))
