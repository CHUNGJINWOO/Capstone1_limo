"""SIM_ONLY cliff observation prototype. No safety or velocity output.
Parameters are illustrative, not calibrated or safe for any robot.
"""
import numpy as np


def depth_to_points(data, width, height, step, encoding, bigendian, fx, fy, cx, cy, stride=4):
    if encoding not in ('16UC1', '32FC1'):
        raise ValueError('unsupported depth encoding')
    if (type(width) is not int or type(height) is not int or width <= 0 or height <= 0
            or type(step) is not int or type(stride) is not int or stride < 1
            or not np.isfinite([fx, fy, cx, cy]).all() or fx <= 0 or fy <= 0):
        raise ValueError('invalid image or camera intrinsics')
    sz = 2 if encoding == '16UC1' else 4
    if step < width*sz or len(data) < step*height:
        raise ValueError('truncated depth image')
    dtype = np.dtype(('>' if bigendian else '<') + ('u2' if sz == 2 else 'f4'))
    d = np.ndarray((height,width),dtype=dtype,buffer=data,strides=(step,sz))[::stride,::stride].astype(np.float32)
    if encoding == '16UC1': d *= .001
    yy,xx = np.mgrid[0:height:stride,0:width:stride]
    good = np.isfinite(d) & (d > 0.05) & (d < 8.0)
    z=d[good]
    return np.column_stack(((xx[good]-cx)*z/fx,(yy[good]-cy)*z/fy,z))


def observe(body_points, *, near=0.25, far=1.0, half_width=0.19, ground_tolerance=0.06, drop=0.12, min_points=5):
    """Classify only directly measured points in base_footprint coordinates.

    A lower surface must be observed beyond observed near ground. Missing rays
    never count as ground or a drop; insufficient ground coverage is UNKNOWN.
    """
    pts=np.asarray(body_points,dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError('points must be Nx3')
    pts=pts[np.isfinite(pts).all(axis=1)]
    corridor=pts[(pts[:,0]>=near)&(pts[:,0]<=far)&(np.abs(pts[:,1])<=half_width)]
    ground=corridor[np.abs(corridor[:,2])<=ground_tolerance]
    low=corridor[corridor[:,2] <= -drop]
    near_ground=ground[ground[:,0] < (near+far)/2]
    left=ground[ground[:,1] < 0]; right=ground[ground[:,1] >= 0]
    potential=low[low[:,0] > (np.min(near_ground[:,0]) if len(near_ground) else far)]
    if len(near_ground)>=min_points and len(potential)>=min_points:
        return {'state':'CLIFF_CANDIDATE','reason':'observed_lower_surface_after_ground','ground_points':len(ground),'drop_points':len(potential),'nearest_drop_x_m':float(np.min(potential[:,0]))}
    if len(near_ground)>=min_points and len(left)>=min_points and len(right)>=min_points and np.any(ground[:,0] >= near + .90*(far-near)):
        return {'state':'GROUND_OBSERVED','reason':'sampled_ground_only_not_clearance_proof','ground_points':len(ground),'drop_points':len(low)}
    return {'state':'UNKNOWN','reason':'insufficient_visible_ground_or_depth','ground_points':len(ground),'drop_points':len(low)}
