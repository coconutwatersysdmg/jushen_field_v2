"""Field roles: hole-only tiles; moving load shares its lowest child pallet."""
from itertools import product


def _mid(box):return ((box[0]+box[2])/2,(box[1]+box[3])/2)


def _iou(a,b):
    intersection=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return intersection/max(1,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection)


def _deduplicate(items,threshold=.5):
    kept=[]
    for item in sorted(items,key=lambda x:x['confidence'],reverse=True):
        if not any(item['class']==other['class'] and _iou(item['box'],other['box'])>threshold for other in kept):kept.append(item)
    return kept


def infer_holes(session,image):
    # holes.pt was trained on wide local crops. Scan overlapping native-pixel
    # strips with this ONE resident model; no pallet/dynamic detector is called.
    width,height=image.size;band=min(height,max(32,round(width/3)));step=max(1,band//2)
    starts=sorted(set([*range(0,max(1,height-band+1),step),max(0,height-band)]));items=[]
    for y in starts:
        for item in session.predict(image.crop((0,y,width,y+band)),[3,4]):
            x1,y1,x2,y2=item['box']
            if (y>0 and y1<2) or (y+band<height and y2>band-2):continue
            items.append(dict(item,box=[x1,y1+y,x2,y2+y]))
    return _deduplicate(items)


def measure_holes(items,size):
    result=dict(task='center',success=False,status='failed',unit='px',pallet_box=None,
        center_x=None,center_y=None,hole_L=None,hole_R=None,failure_reason='未找到同排的左右双孔')
    pairs=[]
    lefts=[x for x in items if x['class']==4];rights=[x for x in items if x['class']==3]
    for left,right in product(lefts,rights):
        l,r=left['box'],right['box'];lc,rc=_mid(l),_mid(r)
        overlap=max(0,min(l[3],r[3])-max(l[1],r[1]))/max(1,min(l[3]-l[1],r[3]-r[1]))
        if len(lefts)==len(rights)==1 or (.15*size[0]<rc[0]-lc[0]<.9*size[0] and overlap>.5 and abs(lc[1]-rc[1])<.7*max(l[3]-l[1],r[3]-r[1])):
            pairs.append(((lc[1]+rc[1])/2,left,right))
    pairs.sort(key=lambda p:p[0],reverse=True)
    if not pairs:return result
    y,left,right=pairs[0]
    lc,rc=_mid(left['box']),_mid(right['box'])
    result.update(success=True,status='success',failure_reason=None,
        hole_L=dict(box=left['box'],center=list(lc),confidence=left['confidence']),
        hole_R=dict(box=right['box'],center=list(rc),confidence=right['confidence']),
        center_x=(lc[0]+rc[0])/2,center_y=y,confidence=min(left['confidence'],right['confidence']),
        method='holes_only_overlapping_tiles_lowest_unambiguous_pair')
    return result


def measure_stack(items):
    # Class 1 is the stationary white mother pallet/carrier. It never travels
    # with the load, so it must not be a baseline or an upper monitored part.
    pallets=sorted((x for x in items if x['class']==2),key=lambda x:_mid(x['box'])[1],reverse=True)
    result=dict(task='offset',success=False,status='failed',unit='px',pallet_box=None,objects=[],
        cargo={},upper_cargo={},upper_pallet={},failure_reason='未检出随货上车的下方托盘')
    if not pallets:return result
    baseline=pallets[0];b=baseline['box'];cy=_mid(b)[1]
    if len(pallets)>1 and abs(cy-_mid(pallets[1]['box'])[1])<5 and _iou(b,pallets[1]['box'])<.6:
        result.update(status='review',failure_reason='底部托盘基准不唯一');return result
    result.update(pallet_box=b,baseline_class=baseline['class'],baseline_confidence=baseline['confidence'])
    def above(item):
        q=item['box'];overlap=max(0,min(q[2],b[2])-max(q[0],b[0]))
        return _mid(q)[1]<cy and overlap>.15*min(q[2]-q[0],b[2]-b[0])
    goods=sorted(_deduplicate([x for x in items if x['class']==0 and above(x)],.8),key=lambda x:_mid(x['box'])[1],reverse=True)
    upper=[p for p in pallets[1:] if above(p)]
    for kind,objects in (('cargo',goods),('upper_pallet',upper)):
        for index,obj in enumerate(objects,1):
            q=obj['box']
            result['objects'].append(dict(key=f'{kind}_{index}',kind=kind,index=index,success=True,box=q,
                confidence=obj['confidence'],left_offset=b[0]-q[0],right_offset=q[2]-b[2],unit='px'))
    for key,kind,index in (('cargo','cargo',1),('upper_cargo','cargo',2),('upper_pallet','upper_pallet',1)):
        result[key]=next((dict(x) for x in result['objects'] if x['kind']==kind and x['index']==index),{})
    result.update(success=bool(goods),status='success' if goods else 'failed',failure_reason=None if goods else '未找到基准托盘上方的货物',
        sign_convention='left=bottom_left-object_left; right=object_right-bottom_right; positive=outward')
    return result
