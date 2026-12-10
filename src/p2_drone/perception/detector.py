"""Classical color/contour perception. No scenario coordinates or flight inputs."""
import math
from pathlib import Path
import time

import yaml

from .geometry import Calibration, RigidTransform, sphere_from_contour, distance_bounds, sphere_box_clearance
from .observations import BalloonObservation, FrameObservations


def load_config(path):
    import numpy as np
    config=yaml.safe_load(Path(path).read_text())
    expected={'schema_version','colors','morphology_kernel_px','min_candidate_area_px','min_area_px','min_circularity','min_solidity','max_axis_ratio','max_ellipse_residual','max_cone_residual_rad','border_margin_px','boundary_offset_px','pixel_uncertainty_px','nominal_radius_m','radius_uncertainty_m','max_source_age_s','future_tolerance_s','stream_timeout_s','camera_frame','camera_translation_body_m','rotation_body_optical','envelope_min_body_m','envelope_max_body_m','envelope_assumed_error_m'}
    if not isinstance(config,dict) or set(config)!=expected or config['schema_version']!=1:
        raise ValueError('unknown/missing perception fields; scenario coordinates forbidden')
    RigidTransform(tuple(map(tuple,config['rotation_body_optical'])),tuple(config['camera_translation_body_m']))
    kernel=config['morphology_kernel_px']
    if type(kernel) is not int or kernel<1 or kernel%2!=1 or kernel>9:
        raise ValueError('invalid morphology kernel')
    numeric=expected-{'schema_version','colors','morphology_kernel_px','camera_frame','camera_translation_body_m','rotation_body_optical','envelope_min_body_m','envelope_max_body_m'}
    if any(isinstance(config[k],bool) or not isinstance(config[k],(float,int)) or not math.isfinite(config[k]) or config[k]<0 for k in numeric):
        raise ValueError('invalid perception scalar')
    if config['nominal_radius_m']<=config['radius_uncertainty_m'] or config['pixel_uncertainty_px']<=0 or config['stream_timeout_s']<=0:
        raise ValueError('invalid uncertainty/timing')
    lo,hi=np.array(config['envelope_min_body_m']),np.array(config['envelope_max_body_m'])
    if lo.shape!=(3,) or hi.shape!=(3,) or not np.isfinite([lo,hi]).all() or (lo>=hi).any():
        raise ValueError('invalid envelope')
    if set(config['colors'])!={'red','green','blue'}: raise ValueError('expected red/green/blue HSV ranges')
    for ranges in config['colors'].values():
        for lower,upper in ranges:
            if len(lower)!=3 or len(upper)!=3 or any(type(v) is not int for v in lower+upper) or not all(0<=a<=b<=limit for a,b,limit in zip(lower,upper,[179,255,255])):
                raise ValueError('invalid HSV interval')
    return config


class BalloonDetector:
    def __init__(self,config):
        self.config=config
        self.transform=RigidTransform(tuple(map(tuple,config['rotation_body_optical'])),tuple(config['camera_translation_body_m']))
        self.last_stamp=None
        self.sequence=0

    def process(self,rgb,calibration,stamp,received=None,current_sim=None):
        import cv2
        import numpy as np
        started=time.monotonic()
        received=started if received is None else received
        self.sequence+=1
        reasons=[]
        if not isinstance(rgb,np.ndarray) or rgb.dtype!=np.uint8 or rgb.shape!=(calibration.height,calibration.width,3): reasons.append('invalid_rgb_frame')
        if isinstance(stamp,bool) or not isinstance(stamp,(int,float)) or not math.isfinite(stamp):
            reasons.append('invalid_timestamp')
            stamp=None
        elif self.last_stamp is not None and stamp<=self.last_stamp: reasons.append('repeated_or_regressive_timestamp')
        if calibration.frame_id!=self.config['camera_frame']: reasons.append('unexpected_camera_frame')
        if current_sim is not None:
            if not math.isfinite(current_sim): reasons.append('invalid_sim_clock')
            elif stamp is not None and math.isfinite(stamp):
                if current_sim-stamp>self.config['max_source_age_s']: reasons.append('stale_image')
                if stamp-current_sim>self.config['future_tolerance_s']: reasons.append('future_image')
        if reasons:
            return FrameObservations(self.sequence,stamp,received,time.monotonic(),False,tuple(reasons)),{},rgb
        self.last_stamp=stamp
        hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
        annotated=rgb.copy()
        masks={}
        observations=[]
        discarded=0
        cfg=self.config
        kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(cfg['morphology_kernel_px'],)*2)
        for color,ranges in cfg['colors'].items():
            mask=np.zeros(hsv.shape[:2],np.uint8)
            for lower,upper in ranges:
                mask|=cv2.inRange(hsv,np.array(lower,dtype=np.uint8),np.array(upper,dtype=np.uint8))
            mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel)
            mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
            masks[color]=mask
            contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
            for contour in sorted(contours,key=lambda c:cv2.boundingRect(c)[:2]):
                area=float(cv2.contourArea(contour))
                if area<cfg['min_candidate_area_px']:
                    discarded+=1
                    continue
                perimeter=cv2.arcLength(contour,True)
                circularity=4*math.pi*area/perimeter**2 if perimeter else 0
                hull_area=cv2.contourArea(cv2.convexHull(contour))
                solidity=area/hull_area if hull_area else 0
                x,y,w,h=cv2.boundingRect(contour)
                moment=cv2.moments(contour)
                centroid=(moment['m10']/moment['m00'],moment['m01']/moment['m00'])
                invalid=[]
                margin=cfg['border_margin_px']
                if x<=margin or y<=margin or x+w>=calibration.width-margin or y+h>=calibration.height-margin: invalid.append('clipped_at_image_border')
                if area<cfg['min_area_px']: invalid.append('too_small')
                if circularity<cfg['min_circularity'] or solidity<cfg['min_solidity']: invalid.append('occluded_fragmented_or_non_spherical')
                diameter=math.sqrt(4*area/math.pi)
                ellipse_residual=math.inf
                if len(contour)>=6:
                    (ex,ey),(ew,eh),angle=cv2.fitEllipse(contour)
                    diameter=math.sqrt(ew*eh)
                    if min(ew,eh)<=0 or max(ew,eh)/min(ew,eh)>cfg['max_axis_ratio']: invalid.append('elongated_or_ambiguous')
                    theta=math.radians(angle)
                    r=np.array([[math.cos(theta),math.sin(theta)],[-math.sin(theta),math.cos(theta)]])
                    coords=(contour.reshape(-1,2)-[ex,ey])@r.T
                    ellipse_residual=float(np.sqrt(np.mean((np.linalg.norm(coords/[ew/2,eh/2],axis=1)-1)**2)))
                if ellipse_residual>cfg['max_ellipse_residual']: invalid.append('poor_silhouette_fit')
                values={}
                if not invalid:
                    try:
                        optical,alpha,residual=sphere_from_contour(contour,calibration,cfg['nominal_radius_m'],cfg['boundary_offset_px'])
                        if residual>cfg['max_cone_residual_rad']: raise ValueError('inconsistent_tangent_cone')
                        bounds,angular=distance_bounds(alpha,cfg['nominal_radius_m'],cfg['radius_uncertainty_m'],cfg['pixel_uncertainty_px'],min(calibration.k[0],calibration.k[4]))
                        distance=float(np.linalg.norm(optical))
                        body=self.transform.apply(optical)
                        position_error=max(distance-bounds[0],bounds[1]-distance)+bounds[1]*math.sin(angular)
                        clearance=sphere_box_clearance(body,cfg['nominal_radius_m'],cfg['envelope_min_body_m'],cfg['envelope_max_body_m'])
                        clearance_error=position_error+cfg['radius_uncertainty_m']+cfg['envelope_assumed_error_m']
                        values=dict(position_optical_m=tuple(map(float,optical)),position_body_flu_m=tuple(map(float,body)),
                                    bearing_optical_rad=(math.atan2(optical[0],optical[2]),math.atan2(optical[1],math.hypot(optical[0],optical[2]))),
                                    camera_center_distance_m=distance,camera_surface_distance_m=distance-cfg['nominal_radius_m'],
                                    center_distance_interval_m=bounds,position_error_bound_m=position_error,
                                    clearance_proxy_m=clearance,clearance_proxy_interval_m=(clearance-clearance_error,clearance+clearance_error))
                    except (ValueError,np.linalg.LinAlgError) as error:
                        invalid.append(str(error))
                quality=max(0,min(1,circularity)*min(1,solidity)*max(0,1-ellipse_residual))
                observation=BalloonObservation(stamp,received,time.monotonic(),f'{self.sequence}:{len(observations)}',color,
                    tuple(map(float,centroid)),(x,y,w,h),float(diameter),area,circularity,quality,not invalid,tuple(invalid),**values)
                observations.append(observation)
                paint=(255,255,255) if observation.valid else (255,180,0)
                cv2.drawContours(annotated,[contour],-1,paint,1)
                cv2.rectangle(annotated,(x,y),(x+w,y+h),paint,1)
                cv2.drawMarker(annotated,tuple(map(round,centroid)),paint,cv2.MARKER_CROSS,8,1)
                label=f'{color} {observation.camera_center_distance_m:.2f}m' if observation.valid else f'{color} INVALID'
                cv2.putText(annotated,label,(x,max(14,y-5)),cv2.FONT_HERSHEY_SIMPLEX,.4,paint,1)
        result=FrameObservations(self.sequence,stamp,received,time.monotonic(),True,() if observations else ('no_detections',),tuple(observations),discarded)
        return result,masks,annotated
