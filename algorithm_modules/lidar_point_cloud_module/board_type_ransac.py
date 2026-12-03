"""Fast XYZ-only RANSAC board-type routing, without point normals or clusters.

Accepts complete extracted trucks in millimetres, Z approximately vertical.
Sampling affects only this routing copy, never the full downstream point cloud.
"""
from time import perf_counter
import numpy as np

DEFAULT=dict(sample_points=4096,distance_mm=50.,iterations=96,max_candidates=5,
    min_candidate_fraction=.025,max_tilt_deg=15.,min_board_fraction=.06,
    min_second_over_main=.15,min_height_separation_mm=120.,seed=42)

def fit_candidates(xyz,parameters=None):
    import open3d as o3d
    cfg=dict(DEFAULT,**(parameters or {}));began=perf_counter()
    xyz=np.asarray(xyz,dtype=np.float64)
    if xyz.ndim!=2 or xyz.shape[1]!=3 or not np.isfinite(xyz).all() or len(xyz)<100:
        raise ValueError('Expected at least 100 finite XYZ-only extracted-truck points in mm')
    rng=np.random.default_rng(cfg['seed'])
    indices=np.sort(rng.choice(len(xyz),min(len(xyz),cfg['sample_points']),replace=False))
    sample=xyz[indices];remaining=np.arange(len(sample));planes=[];rejected=[]
    o3d.utility.random.seed(cfg['seed'])
    for step in range(cfg['max_candidates']):
        if len(remaining)<max(3,cfg['min_candidate_fraction']*len(sample)):break
        cloud=o3d.geometry.PointCloud();cloud.points=o3d.utility.Vector3dVector(sample[remaining])
        equation,inliers=cloud.segment_plane(distance_threshold=cfg['distance_mm'],ransac_n=3,
            num_iterations=cfg['iterations'],probability=.999)
        local=np.asarray(inliers,dtype=np.int64)
        if len(local)<max(30,cfg['min_candidate_fraction']*len(sample)):break
        original=remaining[local];points=sample[original]
        equation=np.asarray(equation,dtype=np.float64);equation/=np.linalg.norm(equation[:3])
        if equation[2]<0:equation=-equation
        tilt=float(np.degrees(np.arccos(np.clip(equation[2],-1,1))))
        item=dict(candidate_index=step,equation=equation.tolist(),points=len(local),
            fraction=len(local)/len(sample),tilt_deg=tilt,center=np.median(points,axis=0).tolist(),
            xy_low=np.quantile(points[:,:2],.02,axis=0).tolist(),
            xy_high=np.quantile(points[:,:2],.98,axis=0).tolist(),
            residual_median_mm=float(np.median(np.abs(points@equation[:3]+equation[3]))))
        item['sample_indices']=original.tolist()
        (planes if tilt<=cfg['max_tilt_deg'] else rejected).append(item)
        keep=np.ones(len(remaining),dtype=bool);keep[local]=False;remaining=remaining[keep]
    return dict(parameters=cfg,original_points=len(xyz),sampled_points=len(sample),
        sample_source_indices=indices.tolist(),planes=planes,rejected_nonhorizontal=rejected,
        fit_seconds=perf_counter()-began)

def decide(fitted,parameters=None):
    cfg=dict(fitted['parameters'],**(parameters or {}));planes=sorted(fitted['planes'],key=lambda p:-p['points'])
    accepted=[p for p in planes if p['fraction']>=cfg['min_board_fraction']]
    if not accepted:return dict(board_type='unknown',board_count=0,reason='没有足够大的近水平平面',accepted_planes=[],parameters=cfg)
    main=accepted[0];main_eq=np.asarray(main['equation']);pairs=[];ignored=[]
    for plane in accepted[1:]:
        eq=np.asarray(plane['equation']);ratio=plane['points']/main['points']
        center=(np.asarray(main['center'])+np.asarray(plane['center']))/2
        z1=-(main_eq[0]*center[0]+main_eq[1]*center[1]+main_eq[3])/main_eq[2]
        z2=-(eq[0]*center[0]+eq[1]*center[1]+eq[3])/eq[2]
        gap=abs(z1-z2)
        evidence=dict(candidate_index=plane['candidate_index'],second_over_main=ratio,
            height_separation_mm=gap)
        if ratio>=cfg['min_second_over_main'] and gap>=cfg['min_height_separation_mm']:
            pairs.append((plane,evidence))
        else:ignored.append(evidence)
    second=pairs[0] if pairs else None
    return dict(board_type='high_low_board' if second else 'single_board',board_count=2 if second else 1,
        reason='找到两个点数充足且高度不同的近水平平面' if second else '只有一个有效底板层，小平面或同层碎片被排除',
        accepted_planes=[main['candidate_index']]+([second[0]['candidate_index']] if second else []),
        second_plane_evidence=second[1] if second else None,ignored_plane_evidence=ignored,parameters=cfg)

def classify_board(xyz,parameters=None):
    start=perf_counter();fitted=fit_candidates(xyz,parameters);result=decide(fitted)
    result.update(algorithm='sampled_iterative_ransac',uses_deep_learning=False,uses_point_normals=False,
        uses_clustering=False,uses_curvature=False,uses_point_labels=False,
        original_points=fitted['original_points'],sampled_points=fitted['sampled_points'],
        geometry_seconds=perf_counter()-start,planes=fitted['planes'],rejected_nonhorizontal=fitted['rejected_nonhorizontal'],
        sample_source_indices=fitted['sample_source_indices'])
    return result
