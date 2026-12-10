"""Read-only Gazebo reference: real poses, camera transform and collision envelope."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def rotate(q, v):
    x,y,z,w=q
    u=(x,y,z)
    dot=sum(a*b for a,b in zip(u,v))
    cross=(y*v[2]-z*v[1],z*v[0]-x*v[2],x*v[1]-y*v[0])
    return [2*dot*u[i]+(2*w*w-1)*v[i]+2*w*cross[i] for i in range(3)]


def multiply(a, b):
    x,y,z,w=a
    u,v,t,s=b
    return [w*u+x*s+y*t-z*v,w*v-x*t+y*s+z*u,w*t+x*v-y*u+z*s,w*s-x*u-y*v-z*t]


def decode_pose(item):
    # Protobuf JSON omits scalar zeros by specification, not missing measurements.
    # Missing entities or whole pose messages remain errors, never zero poses.
    if 'position' not in item or 'orientation' not in item:
        raise ValueError('missing pose message')
    pos=[item['position'].get(axis,0.0) for axis in 'xyz']
    q=[item['orientation'].get(axis,0.0) for axis in 'xyzw']
    if not all(math.isfinite(v) for v in pos+q) or not math.isclose(sum(v*v for v in q),1,abs_tol=1e-6):
        raise ValueError('invalid reference pose')
    return pos,q


def build_reference(raw, world_path, base_path):
    entities={p['name']:p for p in raw['pose'] if p.get('name') in ('x500_0','base_link','camera_link')}
    model_pos,model_q=decode_pose(entities['x500_0'])
    base_pos,base_q=decode_pose(entities['base_link'])
    camera_pos,camera_q=decode_pose(entities['camera_link'])
    world_base=[a+b for a,b in zip(model_pos,rotate(model_q,base_pos))]
    camera_body=rotate([-base_q[0],-base_q[1],-base_q[2],base_q[3]],[a-b for a,b in zip(camera_pos,base_pos)])
    balloons=[]
    world=ET.parse(world_path)
    for model in world.findall('.//model'):
        radius=model.findtext('link/collision/geometry/sphere/radius')
        if radius is not None:
            actual=next(p for p in raw['pose'] if p.get('name')==model.get('name'))
            pos,q=decode_pose(actual)
            balloons.append(dict(id=model.get('name'),position_world_m=pos,radius_m=float(radius),
                                 rgba=model.findtext('.//material/diffuse'),geometry_source='loaded SDF, identical visual/collision sphere'))
    boxes=[]
    rotors=[]
    for link in ET.parse(base_path).findall('.//link'):
        link_pose=list(map(float,link.findtext('pose','0 0 0 0 0 0').split()))
        for collision in link.findall('collision'):
            size=collision.findtext('geometry/box/size')
            if size is None: continue
            dims=list(map(float,size.split()))
            pose=list(map(float,collision.findtext('pose','0 0 0 0 0 0').split()))
            item=dict(link=link.get('name'),link_pose_body_flu=link_pose,collision_pose_link=pose,size_m=dims)
            boxes.append(item)
            if link.get('name').startswith('rotor_'):
                rotors.append(dict(center_body_flu_m=link_pose[:3],swept_radius_m=math.hypot(dims[0]/2,dims[1]/2),thickness_m=dims[2]))
    return dict(reference_only=True,clock_domain='Gazebo simulation',stamp=raw['header']['stamp'],world_axes='ENU',
                model_pose_world=entities['x500_0'],body_origin_world_m=world_base,
                camera_translation_body_flu_m=camera_body,
                camera_rotation_body_xyzw=multiply([-base_q[0],-base_q[1],-base_q[2],base_q[3]],camera_q),
                body_orientation_world_xyzw=multiply(model_q,base_q),
                camera_sensor_axes='FLU; optical frame x right/y down/z forward',
                optical_rotation_rpy_sensor_rad=[-math.pi/2,0,-math.pi/2],
                balloons=balloons,drone_collision_boxes=boxes,propeller_swept_discs=rotors,
                geometry_limitation='Collision proxy and swept propeller boxes; visual meshes/motor housings may extend beyond collisions. Not certified for R04 5 cm or Mini 4 Pro.',
                distance_definitions=dict(center='between origins/centers',camera='from camera optical center',
                                          required='minimum balloon surface to full external drone envelope including swept propellers'),
                distance_certified=False,
                inputs_sha256={str(p):hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in (world_path,base_path)})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--world',type=Path,default=Path('/workspace/simulation/q2/generated/worlds/q2_balloons.sdf'))
    parser.add_argument('--base',type=Path,default=Path('/opt/px4-gazebo/share/gz/models/x500_base/model.sdf'))
    args=parser.parse_args()
    if args.output.exists(): raise SystemExit('Refusing to overwrite evidence')
    raw=json.loads(subprocess.check_output(['gz','topic','-e','-n','1','--json-output','-t','/world/q2_balloons/pose/info'],text=True,timeout=10))
    result=build_reference(raw,args.world,args.base)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    args.output.with_suffix('.raw.json').write_text(json.dumps(raw,indent=2)+'\n')
    print('Independent reference saved; no controller/perception interface used.')
