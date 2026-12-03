"""CUDA acceleration of existing plane support counts, with float64 CPU parity."""
from __future__ import annotations
import numpy as np
import torch


def plane_support_counts_cuda(xyz, planes, threshold, *, device='cuda'):
    """Score the exact CPU-generated candidates, not a different RANSAC search.

    Eager elementwise operations retain the CPU expression's operation order.
    Any candidate with a point close to the threshold is counted again on CPU
    to avoid a floating-point boundary changing the selected inlier set.
    Final ties, residual errors and plane fitting remain on CPU.
    """
    xyz = np.ascontiguousarray(xyz, dtype=np.float64)
    planes = np.ascontiguousarray(planes, dtype=np.float64)
    if not len(planes):
        return np.empty(0, dtype=np.int64)
    with torch.inference_mode():
        points = torch.from_numpy(xyz).to(device)
        candidates = torch.from_numpy(planes).to(device)
        counts = torch.zeros(len(planes), dtype=torch.int64, device=device)
        boundary = torch.zeros(len(planes), dtype=torch.bool, device=device)
        for start in range(0, len(planes), 16):
            p = candidates[start:start+16]
            for point_start in range(0, len(points), 131072):
                q = points[point_start:point_start+131072]
                x = q[:, 0, None]*p[None, :, 0]
                y = q[:, 1, None]*p[None, :, 1]
                z = q[:, 2, None]*p[None, :, 2]
                residual = torch.abs(x + y + z + p[None, :, 3])
                counts[start:start+len(p)] += torch.count_nonzero(residual < threshold, dim=0)
                tolerance = (torch.abs(x)+torch.abs(y)+torch.abs(z)+torch.abs(p[None,:,3])+abs(threshold))*np.finfo(np.float64).eps*64
                boundary[start:start+len(p)] |= torch.any(torch.abs(residual-threshold) <= tolerance, dim=0)
        result = counts.cpu().numpy()
        ambiguous = torch.nonzero(boundary).flatten().cpu().numpy()
    for index in ambiguous:
        plane = planes[index]
        residual = np.abs(xyz[:,0]*plane[0]+xyz[:,1]*plane[1]+xyz[:,2]*plane[2]+plane[3])
        result[index] = np.count_nonzero(residual < threshold)
    return result
