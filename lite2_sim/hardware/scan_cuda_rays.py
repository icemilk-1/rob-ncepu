"""PyCUDA voxel ray fusion for isolated Jetson profiling, Python 3.6 compatible."""

import math
import numpy as np
import pycuda.driver as cuda
from pycuda.compiler import SourceModule


SOURCE = r'''
extern "C" __global__ void integrate(
 const double* points, const long long* counts, const int* ends,
 const double* origin, const long long* lower, const int* shape,
 double resolution, int n, int* state) {
 int row = blockIdx.x * blockDim.x + threadIdx.x;
 if(row >= n) return;
 long long count = counts[row];
 for(long long sample=0; sample<=count; ++sample) {
  double f = (double)sample / (double)count;
  int cell[3];
  for(int axis=0; axis<3; ++axis)
   cell[axis] = (int)floor((origin[axis]+(points[row*3+axis]-origin[axis])*f)/resolution)-lower[axis];
  if(cell[0]<0 || cell[1]<0 || cell[2]<0 || cell[0]>=shape[0] || cell[1]>=shape[1] || cell[2]>=shape[2]) continue;
  int value = sample==count ? ends[row] : 1;
  atomicMax(state+(cell[0]*shape[1]+cell[1])*shape[2]+cell[2], value);
 }
}
'''


class CudaRayProfiler(object):
    """Owns one CUDA context. States use priority unknown/free/support/occupied."""
    def __init__(self):
        cuda.init()
        self.context = cuda.Device(0).make_context()
        try:
            self.module = SourceModule(SOURCE, options=['--fmad=false'], no_extern_c=True)
            self.kernel = self.module.get_function('integrate')
        except Exception:
            self.context.pop()
            self.context.detach()
            raise

    def integrate(self, origin, points, resolution=.05, max_range=5., support_mask=None):
        origin = np.asarray(origin, dtype=np.float64)
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        if origin.shape != (3,) or not np.isfinite(origin).all() or not np.isfinite(points).all():
            raise ValueError('finite xyz rays required')
        if resolution <= 0 or max_range <= 0 or not math.isfinite(resolution+max_range):
            raise ValueError('positive finite resolution and range required')
        if not len(points):
            raise ValueError('empty ray batch')
        support = np.zeros(len(points), dtype=np.bool_) if support_mask is None else np.asarray(support_mask, dtype=np.bool_)
        if support.shape != (len(points),):
            raise ValueError('one support flag per endpoint required')
        delta = points-origin
        lengths = np.linalg.norm(delta, axis=1)
        hit = lengths <= max_range
        points = np.ascontiguousarray(origin+delta*np.minimum(1., max_range/np.maximum(lengths,1e-12))[:,None])
        clipped_delta = points-origin
        squared_lengths = (clipped_delta[:,0]*clipped_delta[:,0] +
                           clipped_delta[:,1]*clipped_delta[:,1] +
                           clipped_delta[:,2]*clipped_delta[:,2])
        counts = np.maximum(1, np.ceil(np.sqrt(squared_lengths)/(resolution*.4))).astype(np.int64)
        ends = np.where(hit, np.where(support, 2, 3), 1).astype(np.int32)
        lower = np.floor(np.minimum(points.min(axis=0),origin)/resolution).astype(np.int64)
        upper = np.floor(np.maximum(points.max(axis=0),origin)/resolution).astype(np.int64)
        shape = (upper-lower+1).astype(np.int32)
        if np.prod(shape.astype(np.int64)) > 25000000:
            raise ValueError('GPU map allocation budget exceeded')
        state = np.zeros(tuple(shape), dtype=np.int32)
        self.kernel(cuda.In(points), cuda.In(counts), cuda.In(ends), cuda.In(origin),
                    cuda.In(lower), cuda.In(shape), np.float64(resolution), np.int32(len(points)),
                    cuda.InOut(state), block=(128,1,1), grid=((len(points)+127)//128,1))
        self.context.synchronize()
        # Match the shared core's state encoding after the atomic priority pass.
        lookup = np.array([0,1,3,2], dtype=np.uint8)
        return lower, lookup[state]

    def close(self):
        self.context.pop()
        self.context.detach()
