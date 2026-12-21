"""Nonperiodic bounded 2D slice reductions for the Euclidean recovery objective."""
import numpy as np


def segment_covered(regions, start, end):
    """Clip a segment to every halfspace set. The intervals must cover [0,1]."""
    intervals = []
    for p in regions:
        a = p.A @ (end-start)
        b = p.b-p.A @ start
        if np.any((a==0) & (b<0)):
            continue
        lo = np.max(b[a<0]/a[a<0],initial=0.)
        hi = np.min(b[a>0]/a[a>0],initial=1.)
        if lo<=hi:
            intervals.append((lo,hi))
    limit = 0.
    for lo,hi in sorted(intervals):
        if lo>limit:
            return False
        limit = max(limit,hi)
    return limit>=1.


def vertices(A,b):
    """Enumerate boundary line pairs of a bounded polygon. Skip uncertain cases."""
    i,j = np.triu_indices(len(b),1)
    x,y = A.T
    det = x[i]*y[j]-x[j]*y[i]
    if np.any((det!=0) & (np.abs(det)<1e-12)):
        return None
    keep = det!=0
    i,j,det = i[keep],j[keep],det[keep]
    v = np.column_stack(((b[i]*y[j]-b[j]*y[i])/det,(x[i]*b[j]-x[j]*b[i])/det))
    v = v[np.all(v@A.T<=b+1e-9,axis=1)]
    return v if len(v)>=3 else None


def contained(v,p):
    return v is not None and np.all(v@p.A.T<=p.b+1e-10)


def maximal_regions(regions):
    """Retain one representative of equivalent sets."""
    kept = []
    for i,p in enumerate(regions):
        v = vertices(p.A,p.b)
        if not any(contained(v,q) for q in kept+regions[i+1:]):
            kept.append(p)
    return kept


def prune_edges(regions,edges):
    """Drop i-j only if their whole overlap lies in k and both replacement edges stay."""
    neighbors = [set() for p in regions]
    for i,j in edges:
        neighbors[i].add(j)
    protected = set()
    for i,j in edges:
        if i>=j or (i,j) in protected:
            continue
        alternatives = neighbors[i] & neighbors[j]
        if not alternatives:
            continue
        p,q = regions[i],regions[j]
        v = vertices(np.vstack((p.A,q.A)),np.r_[p.b,q.b])
        for k in sorted(alternatives):
            if contained(v,regions[k]):
                neighbors[i].remove(j)
                neighbors[j].remove(i)
                protected.update([tuple(sorted((i,k))),tuple(sorted((j,k)))])
                break
    return [e for e in edges if e[1] in neighbors[e[0]]]
