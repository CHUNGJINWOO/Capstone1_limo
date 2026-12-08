"""Observation-only 2.5D ground memory. NEVER a drive-clearance source."""
import hashlib,json,math,os,tempfile
import numpy as np

class GroundMemory:
 def __init__(self,resolution=.05,ground_tolerance=.06,drop_threshold=.12,min_hits=3,max_sigma=.15,max_yaw_sigma=.2,max_jump=.30,max_turn=.35,max_cells=120000):
  vals=(resolution,ground_tolerance,drop_threshold,max_sigma,max_yaw_sigma,max_jump,max_turn)
  if any(not math.isfinite(v) or v<=0 for v in vals) or type(min_hits) is not int or min_hits<1 or type(max_cells) is not int or max_cells<1:raise ValueError('invalid parameters')
  self.res=resolution;self.ground_tol=ground_tolerance;self.drop=drop_threshold;self.min_hits=min_hits;self.max_sigma=max_sigma;self.max_yaw_sigma=max_yaw_sigma;self.max_jump=max_jump;self.max_turn=max_turn;self.max_cells=max_cells
  self.cells={};self.last_stamp=None;self.last_pose=None;self.last_map_odom=None;self.invalid_reason=None
 def invalidate(self,reason):
  if self.invalid_reason is None:self.invalid_reason=reason
 def pose_check(self,stamp,pose,sigma,yaw_sigma,map_odom=None):
  if self.invalid_reason:return False
  if not all(math.isfinite(x) for x in (stamp,*pose,sigma,yaw_sigma)) or sigma<=0 or yaw_sigma<=0 or sigma>self.max_sigma or yaw_sigma>self.max_yaw_sigma:
   self.invalidate('localization_uncertain');return False
  if self.last_stamp is not None and stamp<=self.last_stamp:self.invalidate('stamp_nonmonotonic');return False
  if self.last_pose is not None:
   dt=math.hypot(pose[0]-self.last_pose[0],pose[1]-self.last_pose[1]);da=abs(math.atan2(math.sin(pose[2]-self.last_pose[2]),math.cos(pose[2]-self.last_pose[2])))
   if dt>self.max_jump or da>self.max_turn:self.invalidate('pose_jump');return False
  if map_odom is None or not all(math.isfinite(x) for x in map_odom):self.invalidate('map_odom_unavailable');return False
  if self.last_map_odom is not None:
   delta=math.hypot(map_odom[0]-self.last_map_odom[0],map_odom[1]-self.last_map_odom[1]);angle=abs(math.atan2(math.sin(map_odom[2]-self.last_map_odom[2]),math.cos(map_odom[2]-self.last_map_odom[2])))
   if delta>self.max_jump or angle>self.max_turn:self.invalidate('map_alignment_jump');return False
  self.last_stamp=stamp;self.last_pose=tuple(pose);self.last_map_odom=tuple(map_odom);return True
 def update(self,stamp,pose,sigma,yaw_sigma,xyz_odom,reference_z,map_odom):
  if not self.pose_check(stamp,pose,sigma,yaw_sigma,map_odom):return 0
  if not math.isfinite(reference_z):self.invalidate('ground_reference_unavailable');return 0
  p=np.asarray(xyz_odom,dtype=float)
  if p.ndim!=2 or p.shape[1]!=3:raise ValueError('expected Nx3')
  p=p[np.isfinite(p).all(axis=1)]
  # Only the local sensor horizon is remembered; cap memory and per-frame input.
  p=p[np.hypot(p[:,0]-pose[0],p[:,1]-pose[1])<=4.0][:100000]
  if not len(p):return 0
  keys=np.floor(p[:,:2]/self.res).astype(np.int64);u,inv=np.unique(keys,axis=0,return_inverse=True);count=0
  order=np.argsort(inv); groups=np.bincount(inv); starts=np.concatenate(([0],np.cumsum(groups))); heights=p[order,2]
  for idx,key in enumerate(u):
   vals=heights[starts[idx]:starts[idx+1]]
   if len(vals)<self.min_hits:continue
   lo=float(np.quantile(vals,.2));med=float(np.median(vals));k=(int(key[0]),int(key[1]));old=self.cells.get(k)
   is_risk=lo<=reference_z-self.drop;is_ground=abs(med-reference_z)<=self.ground_tol and float(np.quantile(vals,.8)-lo)<=self.ground_tol
   if not is_risk and not is_ground:continue
   if old is None and len(self.cells)>=self.max_cells:self.invalidate('memory_limit');break
   risk=is_risk or bool(old and old['risk'])
   self.cells[k]={'risk':risk,'height':med,'minimum':min(lo,old['minimum']) if old else lo,'observations':(old['observations'] if old else 0)+len(vals),'stamp':stamp,'pose_sigma_m':sigma,'yaw_sigma_rad':yaw_sigma,'seen_ground':is_ground or bool(old and old['seen_ground'])};count+=1
  return count
 def wheel_sweep(self,pose,distance=0.5,turn=0.0,wheels=((.1,.07),(.1,-.07),(-.1,.07),(-.1,-.07)),radius=.045,step=.025):
  """Sample wheel discs during in-place rotation then a straight segment; risk/unknown only."""
  if self.invalid_reason:return {'state':'UNKNOWN','reason':self.invalid_reason}
  if not all(math.isfinite(x) for x in (*pose,distance,turn,radius,step)) or distance<0 or radius<=0 or step<=0:return {'state':'UNKNOWN','reason':'invalid_sweep'}
  nturn=max(1,int(math.ceil(abs(turn)/.04)));nmove=max(1,int(math.ceil(distance/step)));poses=[(pose[0],pose[1],pose[2]+turn*i/nturn) for i in range(nturn+1)]+[(pose[0]+distance*i/nmove*math.cos(pose[2]+turn),pose[1]+distance*i/nmove*math.sin(pose[2]+turn),pose[2]+turn) for i in range(1,nmove+1)]
  keys=set()
  for x,y,yaw in poses:
   c,s=math.cos(yaw),math.sin(yaw)
   for wx,wy in wheels:
    cx=x+c*wx-s*wy;cy=y+s*wx+c*wy
    for i in range(math.floor((cx-radius)/self.res),math.floor((cx+radius)/self.res)+1):
     for j in range(math.floor((cy-radius)/self.res),math.floor((cy+radius)/self.res)+1):
      dx=max(i*self.res-cx,0,cx-(i+1)*self.res);dy=max(j*self.res-cy,0,cy-(j+1)*self.res)
      if dx*dx+dy*dy<=radius*radius:keys.add((i,j))
  risk=sum(1 for k in keys if self.cells.get(k,{}).get('risk'));unknown=sum(1 for k in keys if k not in self.cells)
  return {'state':'RISK_OVERLAP' if risk else 'UNKNOWN','reason':'remembered_risk' if risk else 'past_ground_not_drive_clearance','cells':len(keys),'risk_cells':risk,'unknown_cells':unknown}
 def save(self,path,metadata):
  payload={'version':1,'resolution':self.res,'invalid_reason':self.invalid_reason,'metadata':metadata,'cells':[{'i':k[0],'j':k[1],**v} for k,v in sorted(self.cells.items())]};data=json.dumps(payload,sort_keys=True,allow_nan=False,separators=(',',':'));wrapper={'sha256':hashlib.sha256(data.encode()).hexdigest(),'payload':payload};directory=os.path.dirname(os.path.abspath(path));fd,tmp=tempfile.mkstemp(prefix='.ground-',dir=directory)
  try:
   with os.fdopen(fd,'w') as f:json.dump(wrapper,f,allow_nan=False);f.flush();os.fsync(f.fileno())
   os.link(tmp,path)  # atomic create only; never overwrite an existing map
  finally:
   if os.path.exists(tmp):os.unlink(tmp)
 @classmethod
 def load(cls,path,expected):
  with open(path) as f:w=json.load(f)
  p=w['payload'];raw=json.dumps(p,sort_keys=True,allow_nan=False,separators=(',',':'))
  if hashlib.sha256(raw.encode()).hexdigest()!=w['sha256'] or p['version']!=1 or p['metadata']!=expected:raise ValueError('map integrity or identity mismatch')
  m=cls(resolution=p['resolution']);m.cells={(x['i'],x['j']):{k:v for k,v in x.items() if k not in ('i','j')} for x in p['cells']};m.invalid_reason=p['invalid_reason'];return m
