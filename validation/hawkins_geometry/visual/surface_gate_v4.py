"""Spot-check low-parallax and reverse visibility with the compiled estimator."""
import ctypes
import numpy as np


def supplemental(adapter, points, origins, observer):
    points=np.ascontiguousarray(points,dtype=np.float64)
    origins=np.ascontiguousarray(origins,dtype=np.float64)
    observer=np.ascontiguousarray(observer,dtype=np.float64)
    assert points.shape==origins.shape==(len(points),3) and observer.shape==(3,)
    if not len(points):return np.zeros(0,dtype=bool)
    assert np.all(np.sum((points-origins)*(points-observer),axis=1)<=0.)
    accepted=np.zeros(len(points),dtype=np.uint8)
    adapter.same_surface_side.argtypes=[ctypes.c_int]+[ctypes.c_void_p]*4
    hits=adapter.same_surface_side(len(points),points.ctypes.data,origins.ctypes.data,
                                   observer.ctypes.data,accepted.ctypes.data)
    assert hits==int(accepted.sum()) and np.all(accepted<=1)
    return accepted.astype(bool)
