"""Conservative geometry-copy filter. Never relabel; retain substantial fragments."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

def screen_floor_outliers(xyz, labels):
    xyz=np.asarray(xyz,float);labels=np.asarray(labels)
    if xyz.shape!=(len(labels),3) or not np.isfinite(xyz).all():
        raise ValueError('Expected matching finite XYZ and labels')
    keep=np.ones(len(labels),bool);reports={}
    for label in (2,3):
        ids=np.flatnonzero(labels==label);points=xyz[ids]
        report=dict(input_points=len(ids),removed=0,reason='no_isolated_tiny_components')
        reports[str(label)]=report
        if len(ids)<20:
            report['reason']='sparse_input_retained_without_filtering';continue
        voxels,inverse,counts=np.unique(np.floor(points/60.).astype(np.int64),axis=0,
            return_inverse=True,return_counts=True)
        if len(voxels)<3:continue
        centers=(voxels+.5)*60.
        tree=cKDTree(centers)
        nearest=tree.query(centers,k=2,workers=1)[0][:,1]
        spacing=float(np.median(nearest))
        link=float(np.clip(3*spacing,150.,240.))
        pairs=tree.query_pairs(link,output_type='ndarray')
        graph=coo_matrix((np.ones(len(pairs),bool),(pairs[:,0],pairs[:,1])),
            shape=(len(voxels),len(voxels))).tocsr()
        n_components,component=connected_components(graph,directed=False)
        mass=np.bincount(component,weights=counts,minlength=n_components)
        main=float(mass.max());big=mass>=max(20.,.01*main)
        big[np.argmax(mass)]=True
        # Long sparse structures and sizeable disconnected surfaces remain.
        small_ids=np.flatnonzero(~big)
        for comp in small_ids:
            if np.ptp(centers[component==comp],axis=0).max()>=3*link:
                big[comp]=True
        core=big[component]
        small=np.flatnonzero(~core)
        gap=max(250.,5*spacing)
        rejected=np.zeros(len(voxels),bool)
        if len(small):
            distances=cKDTree(centers[core]).query(centers[small],workers=1)[0]
            # A tiny island is removed only when every voxel is remote.
            minimum=np.full(n_components,np.inf)
            np.minimum.at(minimum,component[small],distances)
            tiny=mass<max(20.,.002*main)
            bad=(~big)&tiny&(minimum>gap)
            rejected=bad[component]
            keep[ids]=~rejected[inverse]
        report.update(removed=int(np.count_nonzero(rejected[inverse])),voxel_mm=60.,
            components=int(n_components),link_radius_mm=link,remote_distance_mm=gap,
            major_fragment_min_points=max(20.,.01*main),
            tiny_island_max_points=max(20.,.002*main))
        if report['removed']:
            report['reason']='remote_tiny_floor_components_excluded_from_geometry'
    return keep,dict(method='tiny_remote_floor_islands_only_v1',labels_unchanged=True,
        semantic_position_rules_applied=False,labels=reports,
        removed_total=int(np.count_nonzero(~keep)))
