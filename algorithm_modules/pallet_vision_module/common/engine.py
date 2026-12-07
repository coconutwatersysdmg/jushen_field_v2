from pathlib import Path
import json,math,threading,argparse,tempfile,os
from PIL import Image,ImageOps,ImageDraw,ImageFont
from .legacy_measurement import pair_objects,coord
ROOT=Path(__file__).resolve().parents[1]
NAMES={0:'货物',1:'母托盘',2:'子托盘',3:'孔R',4:'孔L'}
def mid(b):return [(b[0]+b[2])/2,(b[1]+b[3])/2]
def rectcrop(b,size):
 x,y=mid(b);w,h=b[2]-b[0],b[3]-b[1];return [max(0,int(x-.65*w)),max(0,int(y-2*h)),min(size[0],math.ceil(x+.65*w)),min(size[1],math.ceil(y+2*h))]
def bottom(items):
 a=sorted([x for x in items if x['class']==2],key=lambda x:mid(x['box'])[1],reverse=True)
 if not a:return None,'未检测到底部子托盘'
 if len(a)>1 and abs(mid(a[0]['box'])[1]-mid(a[1]['box'])[1])<10:return None,'底部目标不唯一'
 return a[0],None
def pair_holes(items,b):
 candidates={}
 for cls in [4,3]:
  good=[]
  for x in items:
   if x['class']!=cls:continue
   c=mid(x['box']);v=x['box'];area=(v[2]-v[0])*(v[3]-v[1]);inter=max(0,min(v[2],b[2])-max(v[0],b[0]))*max(0,min(v[3],b[3])-max(v[1],b[1]))
   if b[0]<=c[0]<=b[2] and b[1]<=c[1]<=b[3] and inter/max(1,area)>.8:good.append(x)
  if len(good)!=1:return None,'孔L或孔R缺失、重复，或不属于同一底部子托盘'
  candidates[cls]=good[0]
 l,r=candidates[4],candidates[3];lc,rc=mid(l['box']),mid(r['box']);w,h=b[2]-b[0],b[3]-b[1]
 if not (.15*w<rc[0]-lc[0]<.9*w) or abs(lc[1]-rc[1])>.4*h:return None,'双孔空间关系不可靠，保持原孔L/孔R类别，不自动交换'
 return (l,r),None
class Detector:
 def __init__(self,weights=None,task='center',imgsz=640,conf=.25,mode=None):
  os.environ.setdefault('YOLO_CONFIG_DIR',str(Path(tempfile.gettempdir())/'pallet_holes_config'))
  import torch;torch.set_num_threads(4)
  from ultralytics import YOLO
  self.weights=Path(weights) if weights else ROOT/'weights'/('direct.pt' if task=='center' else 'offset.pt');self.model=YOLO(str(self.weights));self.imgsz=imgsz;self.conf=conf;self.lock=threading.RLock();self.fine=None;self.fine_size=640
  self.mode=mode or (json.loads((ROOT/'weights/center_config.json').read_text())['mode'] if (ROOT/'weights/center_config.json').exists() else 'direct')
  if self.mode=='roi':
   self.fine=YOLO(str(ROOT/'weights/holes.pt'));self.fine_size=json.loads((ROOT/'weights/center_config.json').read_text()).get('imgsz',640)
  if any(self.model.names.get(k)!=v for k,v in NAMES.items()):raise ValueError('模型类别与已核对的数据字典不符')
 def predict(self,im,classes=None,model=None,imgsz=None):
  with self.lock:p=(model or self.model).predict(im,imgsz=imgsz or self.imgsz,conf=self.conf,classes=classes,device='cpu',verbose=False)[0]
  return [dict(box=b,confidence=c,**{'class':int(k)}) for b,c,k in zip(p.boxes.xyxy.tolist(),p.boxes.conf.tolist(),p.boxes.cls.tolist())]
 def infer(self,source,task):
  im=ImageOps.exif_transpose(source if isinstance(source,Image.Image) else Image.open(source)).convert('RGB')
  if im.width>im.height:raise ValueError('请提供托盘在下方的竖图，先明确旋转方向')
  items=self.predict(im,[2,3,4] if task=='center' else [0,2,3,4]);p,reason=bottom(items)
  if p and self.fine:
   crop=rectcrop(p['box'],im.size);fine=self.predict(im.crop(crop),[3,4],self.fine,self.fine_size)
   for x in fine:
    b=x['box'];x['box']=[b[0]+crop[0],b[1]+crop[1],b[2]+crop[0],b[3]+crop[1]]
   items=[x for x in items if x['class'] not in [3,4]]+fine
  return im,items

def measure(items,task):
 p,reason=bottom(items)
 base=dict(schema_version='2.0',task=task,success=False,status='failed',failure_reason=reason,unit='px',pallet_box=p['box'] if p else None,confidence=p['confidence'] if p else None,center_x=None,center_y=None,hole_L=None,hole_R=None)
 if task=='offset':
  base.update(upper_cargo=dict(success=False,box=None,confidence=None,failure_reason=reason or '尚未识别上层货物'),upper_cargo_box=None,cargo=dict(success=False,box=None,left_offset=None,right_offset=None,unit='px',failure_reason=reason or '尚未测量'),upper_pallet=dict(success=False,box=None,left_offset=None,right_offset=None,unit='px',failure_reason=reason or '尚未测量'))
 if not p:return base
 b=p['box']
 if task=='center':
  for cls,key in [(4,'hole_L'),(3,'hole_R')]:
   a=[x for x in items if x['class']==cls and b[0]<=mid(x['box'])[0]<=b[2] and b[1]<=mid(x['box'])[1]<=b[3]]
   if len(a)==1:base[key]=dict(box=a[0]['box'],center=mid(a[0]['box']),confidence=a[0]['confidence'])
  pair,reason=pair_holes(items,b)
  if reason:base['failure_reason']=reason;return base
  l,r=pair;lc,rc=mid(l['box']),mid(r['box']);base.update(success=True,status='success',failure_reason=None,hole_L=dict(box=l['box'],center=lc,confidence=l['confidence']),hole_R=dict(box=r['box'],center=rc,confidence=r['confidence']),center_x=(lc[0]+rc[0])/2,center_y=(lc[1]+rc[1])/2,confidence=min(p['confidence'],l['confidence'],r['confidence']),method='same_pallet_two_holes_midpoint')
  return base
 def deviation(obj,reason):
  if obj is None:return dict(success=False,left_offset=None,right_offset=None,unit='px',failure_reason=reason,box=None)
  return dict(success=True,left_offset=b[0]-obj['box'][0],right_offset=obj['box'][2]-b[2],unit='px',failure_reason=None,box=obj['box'],confidence=obj['confidence'],measurement_y=b[1])
 idx=items.index(p);pair=next((q for q in pair_objects(items) if q['pallet']==idx),None);cargo=items[pair['goods']] if pair and pair['goods'] is not None else None
 # 上层子托盘必须位于下层货物上沿附近，不能取母托盘或任意高处目标。
 upper=[]
 if cargo:
  for x in items:
   if x['class']!=2 or x is p:continue
   q=x['box'];over=max(0,min(q[2],b[2])-max(q[0],b[0]))/max(1,min(q[2]-q[0],b[2]-b[0]));gap=abs(q[3]-cargo['box'][1])
   if mid(q)[1]<cargo['box'][1]+.1*(cargo['box'][3]-cargo['box'][1]) and over>.5 and gap<max(2*(q[3]-q[1]),.12*(cargo['box'][3]-cargo['box'][1])):upper.append(x)
 u=upper[0] if len(upper)==1 else None
 upper_cargo=None
 if u is not None:
  upper_pair=next((q for q in pair_objects(items) if q['pallet']==items.index(u)),None)
  if upper_pair and upper_pair['goods'] is not None:
   candidate=items[upper_pair['goods']]
   if candidate is not cargo:upper_cargo=candidate
 base['upper_cargo']=dict(success=upper_cargo is not None,box=upper_cargo['box'] if upper_cargo else None,confidence=upper_cargo['confidence'] if upper_cargo else None,failure_reason=None if upper_cargo else '无可靠的上层货物与上层子托盘配对')
 base['upper_cargo_box']=upper_cargo['box'] if upper_cargo else None
 base.update(cargo=deviation(cargo,'底部子托盘对应货物未识别或配对不可靠'),upper_pallet=deviation(u,'无上层子托盘、被遮挡或对应关系不唯一'),cargo_box=cargo['box'] if cargo else None,upper_pallet_box=u['box'] if u else None,sign_convention='left=bottom_left-object_left; right=object_right-bottom_right; positive=outward')
 base.update(success=bool(cargo and u),status='success' if cargo and u else 'partial' if cargo or u else 'failed',failure_reason=None if cargo and u else '部分或全部偏差无法测量；请查看各组状态')
 return base

def apply_boundary_guard(im,items,result,material):
 from .wood_edges import refine
 p,reason=bottom(items)
 result['material_input']=material
 if not p:return
 pair,reason=pair_holes(items,p['box'])
 if material in ['white','black']:
  result['boundary_check']=dict(status='not_applicable',scope='central_wood_support_only',reason='用户明确选择塑料材质；不套用木质边界校正，仍执行原双孔配对')
  return
 if not pair:
  q=dict(status='review',reason=reason)
 else:
  l,r=pair;q=refine(im,l['box'],r['box'],p['box'])
  if q['status']=='nonwood':q=dict(status='review',reason='无法确认中央木支撑的实际边界；请核对材质或人工复核')
 result['boundary_check']=q
 if q['status']!='verified_wood':
  result['success']=False;result['status']='review';result['failure_reason']='中央木支撑边界待复核：'+q.get('reason','证据不足')
  if result['task']=='center':
   result['unverified_model_holes']=dict(hole_L=result.get('hole_L'),hole_R=result.get('hole_R'))
   result.update(center_x=None,center_y=None,hole_L=None,hole_R=None)
  return
 # Only image-derived edges are used. No fitted constant coordinate correction.
 l,r=pair;lb=list(l['box']);rb=list(r['box']);lb[2]=q['left_inner_x'];rb[0]=q['right_inner_x']
 if lb[2]<=lb[0] or rb[2]<=rb[0]:
  result.update(success=False,status='review',failure_reason='孔口边界不合理，拒绝定位',center_x=None,center_y=None,hole_L=None,hole_R=None);return
 result['model_holes_before_refinement']=dict(hole_L=l['box'],hole_R=r['box'])
 result['hole_L']=dict(box=lb,center=mid(lb),confidence=l['confidence']);result['hole_R']=dict(box=rb,center=mid(rb),confidence=r['confidence'])
 if result['task']=='center':
  result.update(success=True,status='success',failure_reason=None,center_x=(mid(lb)[0]+mid(rb)[0])/2,center_y=(mid(lb)[1]+mid(rb)[1])/2,method='same_pallet_two_holes_midpoint_image_supported_inner_edges')

def draw(im,r,path):
 im=im.copy();d=ImageDraw.Draw(im);font=ImageFont.load_default(size=max(16,im.width//55));p=r.get('pallet_box');lw=max(2,im.width//400)
 def box(b,col,label):
  if b:d.rectangle(b,outline=col,width=lw);d.text((b[0],max(0,b[1]-(52 if label=='Bottom child pallet' else 24))),label,fill=col,font=font,stroke_width=1,stroke_fill='white')
 box(p,'#00baff','Bottom child pallet')
 if r['task']=='center':
  for key,col in [('hole_L','#d500f9'),('hole_R','#00d090')]:
   h=r.get(key)
   if h:
    box(h['box'],col,key);x,y=h['center'];d.ellipse((x-5,y-5,x+5,y+5),fill=col)
  if r['success']:
   d.line((*r['hole_L']['center'],*r['hole_R']['center']),fill='white',width=lw);x,y=r['center_x'],r['center_y'];d.ellipse((x-9,y-9,x+9,y+9),fill='red');d.text((x+12,y),f'({x:.2f}, {y:.2f})',fill='red',font=font,stroke_width=1,stroke_fill='white')
 else:
  box(r.get('upper_cargo_box'),'#f04460','Upper cargo')
  for i,(key,col,label) in enumerate([('cargo','#ff8b22','Lower cargo'),('upper_pallet','#b750ff','Upper child pallet')]):
   v=r.get(key,{})
   box(v.get('box'),col,label)
   if v.get('success'):
    q=v['box'];y=p[3]+35+i*65
    for side,x1,x2 in [('left',q[0],p[0]),('right',p[2],q[2])]:
     d.line((x1,p[1],x1,y,x2,y,x2,p[1]),fill=col,width=lw);text=f'{label} {side}: {v[side+"_offset"]:+.2f}px';tw=d.textbbox((0,0),text,font=font)[2];tx=max(4,min(im.width-tw-6,(x1+x2)/2));d.text((tx,min(im.height-30,y)),text,fill=col,font=font,stroke_width=1,stroke_fill='white')
 if r['status']!='success':d.text((20,20),r['status']+': measurement incomplete',fill='red',font=font)
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);im.save(path);return str(path)
def detect(source,task,weights=None,detector=None,output=None,material='auto',pipeline=None,**kwargs):
 try:
  session=detector or Detector(weights,task,**kwargs)
  if pipeline=='field':
   from .field_measurement import infer_holes,measure_holes,measure_stack
   im=ImageOps.exif_transpose(source if isinstance(source,Image.Image) else Image.open(source)).convert('RGB')
   if im.width>im.height:raise ValueError('现场检测需要先将照片转正')
   items=infer_holes(session,im) if task=='center' else session.predict(im,[0,2])
   r=measure_holes(items,im.size) if task=='center' else measure_stack(items)
  else:
   im,items=session.infer(source,task);r=measure(items,task);apply_boundary_guard(im,items,r,material)
  r.update(image=str(source) if not isinstance(source,Image.Image) else None,image_size=list(im.size),weights=str(session.weights))
  if output:r['visualization_path']=draw(im,r,output)
  return r
 except Exception as e:return dict(task=task,success=False,status='failed',failure_reason=str(e),unit='px',pallet_box=None,hole_L=None,hole_R=None,center_x=None,center_y=None,cargo=dict(success=False,left_offset=None,right_offset=None),upper_pallet=dict(success=False,left_offset=None,right_offset=None))
def batch(source,task,weights=None,output=None,material='auto',**kwargs):
 try:session=Detector(weights,task,**kwargs)
 except Exception as exc:return dict(task=task,total=1,successful=0,partial=0,results=[dict(success=False,status='failed',failure_reason=str(exc))])
 p=Path(source);files=sorted(f for f in p.rglob('*') if f.suffix.lower() in ['.png','.jpg','.jpeg','.bmp'] and (output is None or not f.resolve().is_relative_to(Path(output).resolve()))) if p.is_dir() else [p];rows=[]
 for f in files:
  rel=f.relative_to(p) if p.is_dir() else Path(f.name);target=Path(output)/'images'/rel.with_suffix('.jpg') if output else None;known={'木质':'wood','白色':'white','黑色':'black'};m=material if material!='auto' else known.get(f.parent.name,'auto');r=detect(f,task,detector=session,output=target,material=m);rows.append(r)
  if output:
   j=Path(output)/'json'/rel.with_suffix('.json');j.parent.mkdir(parents=True,exist_ok=True);j.write_text(json.dumps(r,ensure_ascii=False,indent=2))
 result=dict(task=task,total=len(rows),successful=sum(x['success'] for x in rows),partial=sum(x['status']=='partial' for x in rows),results=rows)
 if output:(Path(output)/'results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
 return result
def cli(task):
 p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--weights');p.add_argument('--output',default=str(ROOT/'results'/('new_'+task)));p.add_argument('--imgsz',type=int,default=640);p.add_argument('--conf',type=float,default=.25);p.add_argument('--mode',choices=['direct','roi']);p.add_argument('--material',choices=['auto','wood','white','black'],default='auto');a=p.parse_args();print(json.dumps(batch(a.source,task,a.weights,a.output,imgsz=a.imgsz,conf=a.conf,mode=a.mode,material=a.material),ensure_ascii=False,indent=2))
