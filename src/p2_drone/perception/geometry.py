"""Calibrated sphere tangent cone and proper rigid transforms; no ROS or truth."""
from dataclasses import dataclass
import math



@dataclass(frozen=True)
class Calibration:
    width: int
    height: int
    k: tuple[float, ...]
    d: tuple[float, ...] = ()
    frame_id: str = 'q2_camera_optical_frame'

    def __post_init__(self):
        import numpy as np
        k=np.asarray(self.k,dtype=float)
        if (type(self.width) is not int or type(self.height) is not int or min(self.width,self.height)<=0
                or k.size!=9 or not np.isfinite(k).all() or not np.isfinite(self.d).all()
                or k[0]<=0 or k[4]<=0 or not np.allclose(k[[1,3,6,7,8]],[0,0,0,0,1])
                or len(self.d) not in (0,4,5,8,12,14) or not self.frame_id):
            raise ValueError('invalid/unsupported calibration')


@dataclass(frozen=True)
class RigidTransform:
    rotation: tuple
    translation: tuple

    def __post_init__(self):
        import numpy as np
        r=np.asarray(self.rotation,dtype=float)
        t=np.asarray(self.translation,dtype=float)
        if r.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(r).all() or not np.isfinite(t).all() or not np.allclose(r.T@r,np.eye(3),atol=1e-7) or not np.isclose(np.linalg.det(r),1,atol=1e-7):
            raise ValueError('not a proper rigid transform')

    def apply(self,point):
        import numpy as np
        return np.asarray(self.rotation)@np.asarray(point)+np.asarray(self.translation)

    def inverse(self):
        import numpy as np
        r=np.asarray(self.rotation).T
        return RigidTransform(tuple(map(tuple,r)),tuple(-r@np.asarray(self.translation)))


def sphere_from_contour(points, calibration, radius, offset_px=0.5):
    """Tangent unit rays lie on plane n·ray=cos(alpha); center=R*n/sin(alpha)."""
    import cv2
    import numpy as np
    pixels=np.asarray(points,dtype=float).reshape(-1,2)
    if len(pixels)<6 or not np.isfinite(pixels).all() or not math.isfinite(radius) or radius<=0:
        raise ValueError('insufficient/invalid sphere contour')
    if offset_px:
        center=pixels.mean(axis=0)
        radial=pixels-center
        pixels=pixels+offset_px*radial/np.maximum(np.linalg.norm(radial,axis=1)[:,None],1e-9)
    normalized=cv2.undistortPoints(pixels.reshape(-1,1,2),np.array(calibration.k).reshape(3,3),np.array(calibration.d) if calibration.d else None).reshape(-1,2)
    rays=np.column_stack([normalized,np.ones(len(normalized))])
    rays/=np.linalg.norm(rays,axis=1)[:,None]
    mean=rays.mean(axis=0)
    _,singular,vh=np.linalg.svd(rays-mean,full_matrices=False)
    axis=vh[-1]
    if axis[2]<0: axis=-axis
    cosine=float(axis@mean)
    if not 0<cosine<1 or singular[1]<1e-8:
        raise ValueError('degenerate tangent cone')
    alpha=math.acos(cosine)
    residual=float(np.sqrt(np.mean((rays@axis-cosine)**2))/math.sin(alpha))
    distance=radius/math.sin(alpha)
    return distance*axis,alpha,residual


def distance_bounds(alpha,radius,radius_error,pixel_error,focal):
    angular=math.atan(pixel_error/focal)
    if alpha<=angular or alpha+angular>=math.pi/2 or radius_error>=radius:
        raise ValueError('unbounded monocular range')
    return ((radius-radius_error)/math.sin(alpha+angular),(radius+radius_error)/math.sin(alpha-angular)),angular


def sphere_box_clearance(center,radius,lower,upper):
    """Signed sphere-to-body-axis-aligned-box proxy, orientation dependent."""
    import numpy as np
    lower,upper=np.asarray(lower),np.asarray(upper)
    q=np.abs(np.asarray(center)-(lower+upper)/2)-(upper-lower)/2
    signed=np.linalg.norm(np.maximum(q,0))+min(float(np.max(q)),0)
    return float(signed-radius)
