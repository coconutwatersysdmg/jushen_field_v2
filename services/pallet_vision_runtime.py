"""Resident delivery models; inference and overlays use the same upright pixels."""
from pathlib import Path
from threading import RLock
import hashlib,json
import cv2
from PIL import Image
from services.mech_geometry import locate_pick_center,measure_stack_offsets

ROOT=Path(__file__).resolve().parents[1]/'algorithm_modules/pallet_vision_module'
_SIGNATURES={}


class PalletVisionRuntime:
    def __init__(self,detector_factory=None,hole_detector=None):
        self._models={};self._versions={};self._lock=RLock();self._factory=detector_factory
        self._hole_detector=hole_detector  # 可注入的整图双孔检测器；None 时按需要懒加载

    def _get_hole_detector(self):
        if self._hole_detector is None:
            from services.hole_full_detector import detect_holes
            self._hole_detector=detect_holes
        return self._hole_detector

    def _create_detector(self,task):
        if self._factory:return self._factory(task)
        from algorithm_modules.pallet_vision_module.common.engine import Detector
        return Detector(weights=ROOT/'weights'/('holes.pt' if task=='center' else 'direct.pt'),task=task,mode='direct')

    @staticmethod
    def model_signature(phase,material='auto'):
        files=[ROOT/'weights'/('holes_full_best.pt' if phase=='pick' else 'direct.pt')]
        files += list((ROOT/'common').glob('*.py'))+[Path(__file__),Path(__file__).with_name('mech_geometry.py'),Path(__file__).with_name('mech_depth_projection.py'),Path(__file__).with_name('pallet_positions.py')]
        if phase=='pick':
            files.append(Path(__file__).with_name('mech_pick_radius.py'))
            files.append(Path(__file__).with_name('hole_full_detector.py'))
        else:files.append(Path(__file__).with_name('mech_lateral_offset.py'))
        profile=ROOT.parents[1]/'camera_config/mech_calibration.json'
        if profile.is_file():files.append(profile)
        version=(phase,material,tuple((str(p),p.stat().st_size,p.stat().st_mtime_ns) for p in sorted(files)))
        if version in _SIGNATURES:return _SIGNATURES[version]
        h=hashlib.sha256(f'{phase}|{material}|full-image-holes-direct-stack-world-v3'.encode())
        for path in sorted(files):h.update(path.read_bytes())
        _SIGNATURES[version]=h.hexdigest()
        return _SIGNATURES[version]

    def process(self,bgr,phase,*,material='auto',bundle=None,capture_pose=None,cached_prediction=None,focus_edge=None):
        if phase not in ('pick','place'):raise ValueError('缺少明确的插孔/监测阶段')
        from algorithm_modules.pallet_vision_module.common import engine
        rotated=bgr.shape[1]>bgr.shape[0];size=(bgr.shape[1],bgr.shape[0])
        upright=cv2.rotate(bgr,cv2.ROTATE_90_CLOCKWISE) if rotated else bgr.copy()
        task='center' if phase=='pick' else 'offset'
        if cached_prediction is not None:prediction=dict(cached_prediction)
        elif phase=='pick':
            # 新交付整图双孔模型只认原始横图（宽>高）。bgr 是相机原图：
            # rotated=True 表示它本就是横图（upright 才需要旋转），直接送入；
            # rotated=False 表示已是竖图，先确定性转回横图（90CCW，可逆），不猜测。
            original=cv2.rotate(bgr,cv2.ROTATE_90_COUNTERCLOCKWISE) if not rotated else bgr
            prediction=self._get_hole_detector()(Image.fromarray(cv2.cvtColor(original,cv2.COLOR_BGR2RGB)))
        else:
            with self._lock:
                weight=ROOT/'weights'/'direct.pt'
                version=(weight.name,weight.stat().st_size,weight.stat().st_mtime_ns)
                if task not in self._models or self._versions.get(task)!=version:
                    self._models[task]=self._create_detector(task)
                    self._versions[task]=version
                prediction=engine.detect(Image.fromarray(cv2.cvtColor(upright,cv2.COLOR_BGR2RGB)),task,
                    detector=self._models[task],material=material,pipeline='field')
        prediction.update(original_image_size=list(size),model_image_size=[upright.shape[1],upright.shape[0]],rotation_clockwise_deg=90 if rotated else 0)
        if phase=='place':
            prediction.pop('monitoring_focus',None)
            if focus_edge in ('left','right'):
                offsets={key:obj[focus_edge+'_offset'] for key in ('cargo','upper_pallet','upper_cargo')
                    if (obj:=prediction.get(key) or {}).get('success') and obj.get(focus_edge+'_offset') is not None}
                prediction['monitoring_focus']=dict(edge=focus_edge,orientation='upright',unit='px',offsets=offsets)
        world=locate_pick_center(prediction,bundle,size,rotated,capture_pose) if phase=='pick' else measure_stack_offsets(prediction,bundle,size,rotated,capture_pose,focus_edge=focus_edge)
        self._draw(upright,prediction,world)
        return prediction,upright,world

    @staticmethod
    def _draw(image,result,world=None):
        def box(value,color):
            if value is not None:
                x1,y1,x2,y2=map(lambda x:int(round(x)),value);cv2.rectangle(image,(x1,y1),(x2,y2),color,3)
        box(result.get('pallet_box'),(255,190,0))
        if result.get('task')=='center':
            for key,color in (('hole_L',(220,30,220)),('hole_R',(70,220,0))):
                hole=result.get(key)
                if hole:box(hole.get('box'),color)
            if result.get('success') and result.get('center_x') is not None:
                centers=[tuple(round(v) for v in result[key]['center']) for key in ('hole_L','hole_R') if result.get(key)]
                if len(centers)==2:
                    cv2.line(image,centers[0],centers[1],(255,255,255),2,cv2.LINE_AA)
                    for point in centers:cv2.circle(image,point,4,(65,230,65),-1,cv2.LINE_AA)
                cv2.circle(image,(round(result['center_x']),round(result['center_y'])),6,(0,0,255),-1)
            else:
                for hole in (result.get('unverified_model_holes') or {}).values():
                    if hole:box(hole.get('box'),(0,155,255))
        else:
            focus=(result.get('monitoring_focus') or {}).get('edge')
            candidate_mode=(world or {}).get('method')=='two_d_candidate_lateral_depth_estimate'
            selected=(world or {}).get('selected_object_key')
            measured={obj['key']:obj for obj in (world or {}).get('objects',[])}
            objects=result.get('objects') or [dict(result[key],key=key,kind=key) for key in ('cargo','upper_pallet','upper_cargo') if (result.get(key) or {}).get('box')]
            for obj in objects:
                color=(30,135,255) if obj['kind']=='cargo' else (220,60,170)
                box(obj.get('box'),color)
                if not obj.get('box'):continue
                if candidate_mode and obj['key']!=selected:continue
                if focus in ('left','right'):
                    x1,y1,x2,y2=map(lambda x:int(round(x)),obj['box']);x=x1 if focus=='left' else x2
                    cv2.line(image,(x,y1),(x,y2),(65,230,65),6,cv2.LINE_AA)
                value=measured.get(obj['key'],{}).get('outward_mm')
                label=f'~{value:.1f} mm' if value is not None and candidate_mode else f'{value:.1f} mm' if value is not None else '--- mm'
                text=f"{obj['key']} {(focus or '').upper()}: {label}"
                y=max(95 if candidate_mode else 30,min(image.shape[0]-10,int(obj['box'][1])-10))
                cv2.putText(image,text,(10,y),cv2.FONT_HERSHEY_SIMPLEX,.8,color,2,cv2.LINE_AA)
            if result.get('pallet_box'):
                b=result['pallet_box'];cv2.putText(image,'BASE: loading pallet',(max(5,int(b[0])),min(image.shape[0]-10,int(b[3])+25)),cv2.FONT_HERSHEY_SIMPLEX,.8,(255,190,0),2,cv2.LINE_AA)
                if candidate_mode and focus in ('left','right'):
                    x=int(round(b[0] if focus=='left' else b[2]))
                    cv2.line(image,(x,int(b[1])),(x,int(b[3])),(65,230,65),5,cv2.LINE_AA)
            if candidate_mode:
                value=(world or {}).get('candidate_outward_mm')
                label=f'~{value:.1f} mm' if value is not None else '--- mm (reference depth unavailable)'
                cv2.putText(image,'2D SELECTED OUTWARD: '+label,(15,45),cv2.FONT_HERSHEY_SIMPLEX,.9,(0,180,240),2,cv2.LINE_AA)
                return
            maximum=(world or {}).get('max_outward_mm');observed=(world or {}).get('observed_max_outward_mm')
            label=f'{maximum:.1f} mm' if maximum is not None else f'>= {observed:.1f} mm (partial)' if observed is not None and observed>0 else '--- mm (depth unavailable)'
            color=(30,70,240) if (observed or 0)>0 else (65,200,65) if maximum==0 else (0,180,240)
            cv2.putText(image,'MAX OUTWARD: '+label,(15,45),cv2.FONT_HERSHEY_SIMPLEX,1.,color,2,cv2.LINE_AA)
