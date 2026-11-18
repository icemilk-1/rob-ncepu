"""Conservative observed-voxel checks for swept, tilted body envelopes.

This data-only module grants no execution authority. Unknown volume always
rejects a trajectory. Dimensions describe a fixed envelope in the body frame.
"""

import math

import numpy as np

from navigation_core.terrain import tilt_rotation

try:
    from numba import njit
except ImportError:  # Keep the guard usable in minimal ROS/Python installs.
    njit = None


_DENSE_GROWTH_MARGIN_CELLS = 20
_MAX_DENSE_MAP_CELLS = 100_000_000


if njit is not None:
    @njit(cache=True)
    def _integrate_rays_numba(origin, points, hit_mask, support_mask, resolution, lower_idx, state):
        """Rasterize rays as 0 unknown/1 free/2 obstacle/3 support."""
        for row in range(points.shape[0]):
            dx = points[row, 0]-origin[0]
            dy = points[row, 1]-origin[1]
            dz = points[row, 2]-origin[2]
            length = math.sqrt(dx*dx+dy*dy+dz*dz)
            count = max(1, int(math.ceil(length/(resolution*.4))))
            for sample in range(count+1):
                fraction = sample/count
                x = int(math.floor((origin[0]+dx*fraction)/resolution))
                y = int(math.floor((origin[1]+dy*fraction)/resolution))
                z = int(math.floor((origin[2]+dz*fraction)/resolution))
                ix, iy, iz = x-lower_idx[0], y-lower_idx[1], z-lower_idx[2]
                if sample == count and hit_mask[row]:
                    state[ix, iy, iz] = 2
                elif sample == count and support_mask[row]:
                    if state[ix, iy, iz] != 2:
                        state[ix, iy, iz] = 3
                else:
                    if state[ix, iy, iz] != 2 and state[ix, iy, iz] != 3:
                        state[ix, iy, iz] = 1


def body_rotation(pose):
    yaw = pose[5]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ tilt_rotation(pose[3], pose[4])


class BodyEnvelope(object):
    def __init__(self, lower, upper, margin_m, provenance):
        self.lower = np.asarray(lower, dtype=float)
        self.upper = np.asarray(upper, dtype=float)
        self.margin_m = float(margin_m)
        self.provenance = str(provenance)
        if (self.lower.shape != (3,) or self.upper.shape != (3,)
                or not np.isfinite([self.lower, self.upper]).all()
                or np.any(self.upper <= self.lower)
                or not math.isfinite(self.margin_m) or self.margin_m < 0
                or not self.provenance):
            raise ValueError("finite body bounds, nonnegative margin and provenance required")

    @property
    def center(self):
        return (self.lower + self.upper) / 2

    @property
    def half_size(self):
        return (self.upper - self.lower) / 2


class ObservedVoxelMap(object):
    """Explicit occupied/free evidence in one frame and one clock domain.

    Occupied wins over free, including conflicting ray returns. Rebuild maps
    from each synchronized input window to avoid silently retaining stale frees.
    """
    def __init__(self, resolution_m, frame_id, timestamp_s, occupied=(), free=(), support=()):
        self.resolution_m = float(resolution_m)
        self.frame_id = str(frame_id)
        self.timestamp_s = float(timestamp_s)
        if (not math.isfinite(self.resolution_m) or self.resolution_m <= 0
                or not math.isfinite(self.timestamp_s) or not self.frame_id):
            raise ValueError("invalid voxel map metadata")
        self._occupied = set(tuple(int(v) for v in cell) for cell in occupied)
        self._free = set(tuple(int(v) for v in cell) for cell in free) - self._occupied
        self._support = set(tuple(int(v) for v in cell) for cell in support) - self._occupied - self._free
        self._dense_state = None
        self._dense_lower_idx = None

    @property
    def occupied(self):
        return self._occupied if self._dense_state is None else _VoxelStateView(self, 2)

    @property
    def free(self):
        return self._free if self._dense_state is None else _VoxelStateView(self, 1)

    @property
    def support(self):
        return self._support if self._dense_state is None else _VoxelStateView(self, 3)

    def integrate_rays(self, origin, endpoints, max_range_m=None, support_mask=None):
        origin = np.asarray(origin, dtype=float)
        points = np.asarray(endpoints, dtype=float).reshape(-1, 3)
        if (origin.shape != (3,) or not np.isfinite(origin).all() or not np.isfinite(points).all()
                or (max_range_m is not None and
                    (not math.isfinite(float(max_range_m)) or float(max_range_m) <= 0))):
            raise ValueError("rays must have finite origins and endpoints")
        support_mask = (np.zeros(len(points), dtype=np.bool_) if support_mask is None
                        else np.asarray(support_mask, dtype=np.bool_))
        if support_mask.shape != (len(points),):
            raise ValueError("support_mask must have one flag per ray endpoint")
        # Sampling at less than half a voxel preserves the conservative
        # observation rule. An optional compiled pass keeps full LiDAR frames
        # within a practical CPU budget; the NumPy fallback stays dependency-free.
        if not len(points):
            return
        raw_delta = points-origin
        raw_lengths = np.linalg.norm(raw_delta, axis=1)
        hit_mask = np.ones(len(points), dtype=np.bool_)
        if max_range_m is not None:
            max_range = float(max_range_m)
            hit_mask = raw_lengths <= max_range
            scale = np.minimum(1.0, max_range/np.maximum(raw_lengths, 1e-12))
            points = origin+raw_delta*scale[:, None]
            support_mask &= hit_mask
        hit_mask &= ~support_mask
        if njit is not None and self._dense_state is not None:
            lower = np.floor(np.minimum(points.min(axis=0), origin)/self.resolution_m).astype(np.int64)
            upper = np.floor(np.maximum(points.max(axis=0), origin)/self.resolution_m).astype(np.int64)
            dense_shape = np.asarray(self._dense_state.shape)
            dense_upper = self._dense_lower_idx+dense_shape-1
            if np.all(lower >= self._dense_lower_idx) and np.all(upper <= dense_upper):
                _integrate_rays_numba(origin, points, hit_mask, support_mask,
                                      self.resolution_m, self._dense_lower_idx,
                                      self._dense_state)
                return
            # Small pose/noise changes can move a ray endpoint just outside the
            # initial dense bounds. Keep the four-state array and grow it with
            # unknown cells; converting the entire accumulated map into Python
            # tuple sets makes every later LiDAR update several seconds slower.
            grown_lower = np.minimum(self._dense_lower_idx, lower)-_DENSE_GROWTH_MARGIN_CELLS
            grown_upper = np.maximum(dense_upper, upper)+_DENSE_GROWTH_MARGIN_CELLS
            grown_shape = grown_upper-grown_lower+1
            if np.prod(grown_shape, dtype=np.int64) <= _MAX_DENSE_MAP_CELLS:
                grown_state = np.zeros(tuple(int(v) for v in grown_shape), dtype=np.uint8)
                offset = self._dense_lower_idx-grown_lower
                old_slices = tuple(slice(int(start), int(start+size))
                                   for start, size in zip(offset, dense_shape))
                grown_state[old_slices] = self._dense_state
                self._dense_state = grown_state
                self._dense_lower_idx = grown_lower
                _integrate_rays_numba(origin, points, hit_mask, support_mask,
                                      self.resolution_m, self._dense_lower_idx,
                                      self._dense_state)
                return
            self._occupied.update(map(tuple, np.argwhere(self._dense_state == 2)+self._dense_lower_idx))
            self._free.update(map(tuple, np.argwhere(self._dense_state == 1)+self._dense_lower_idx))
            self._support.update(map(tuple, np.argwhere(self._dense_state == 3)+self._dense_lower_idx))
            self._dense_state, self._dense_lower_idx = None, None
        if njit is not None and not self._occupied and not self._free and not self._support:
            # Start with unknown guard cells so normal frame-to-frame endpoint
            # jitter does not force an immediate representation conversion.
            lower_idx = (np.floor(np.minimum(points.min(axis=0), origin)/self.resolution_m).astype(np.int64)
                         - _DENSE_GROWTH_MARGIN_CELLS)
            upper_idx = (np.floor(np.maximum(points.max(axis=0), origin)/self.resolution_m).astype(np.int64)
                         + _DENSE_GROWTH_MARGIN_CELLS)
            shape = upper_idx-lower_idx+1
            if np.prod(shape, dtype=np.int64) <= _MAX_DENSE_MAP_CELLS:
                state = np.zeros(tuple(int(v) for v in shape), dtype=np.uint8)
                _integrate_rays_numba(origin, points, hit_mask, support_mask,
                                      self.resolution_m, lower_idx, state)
                self._dense_state, self._dense_lower_idx = state, lower_idx
                return
        origin_cell = np.floor(origin / self.resolution_m).astype(np.int64)
        delta = points-origin
        lengths = np.linalg.norm(delta, axis=1)
        counts = np.maximum(1, np.ceil(lengths / (self.resolution_m*.4)).astype(np.int64))
        max_count = int(counts.max())
        free_cells = set()
        occupied_cells = set()
        support_cells = set()
        chunk_size = 1024
        for begin in range(0, len(points), chunk_size):
            end = min(len(points), begin+chunk_size)
            local_counts = counts[begin:end]
            local_delta = delta[begin:end]
            endpoints_cell = np.floor(points[begin:end] / self.resolution_m).astype(np.int64)
            local_support = support_mask[begin:end]
            for sample_index in range(max_count+1):
                active = sample_index <= local_counts
                if not np.any(active):
                    continue
                fraction = np.minimum(sample_index / local_counts, 1.0)
                cells = np.floor((origin + local_delta*fraction[:, None]) /
                                 self.resolution_m).astype(np.int64)
                is_endpoint = active & (sample_index == local_counts)
                is_hit = is_endpoint & hit_mask[begin:end]
                if np.any(is_hit):
                    occupied_cells.update(map(tuple, endpoints_cell[is_hit]))
                is_support = is_endpoint & local_support
                if np.any(is_support):
                    support_cells.update(map(tuple, endpoints_cell[is_support]))
                is_free = active & ~is_hit & ~is_support
                if np.any(is_free):
                    free_cells.update(map(tuple, cells[is_free]))
        self._occupied.update(occupied_cells)
        self._support.update(support_cells)
        self._support.difference_update(self._occupied)
        self._free.update(free_cells)
        self._free.difference_update(self._occupied)
        self._free.difference_update(self._support)


class SpatialGuard(object):
    def __init__(self, envelope, max_age_s=.36, max_voxels_per_pose=250000):
        self.envelope = envelope
        self.max_age_s = float(max_age_s)
        self.max_voxels_per_pose = int(max_voxels_per_pose)

    def check(self, poses, voxel_map, now_s, frame_id, support_valid=False):
        """Check piecewise-linear xyz and shortest Euler-angle interpolation.

        Each interval is expanded by a surface-displacement bound. This covers
        the motion between samples, including pure rotation. Supplied poses
        must already bound the executed trajectory and include the current pose.
        """
        poses = np.asarray(poses, dtype=float)
        result = dict(safe=False, reason="invalid_trajectory", checked_poses=0,
                      minimum_clearance_lower_bound_m=None, occupied_cells=0, unknown_cells=0,
                      support_cells=0, support_body_intersections=0)
        if poses.ndim != 2 or poses.shape[1] != 6 or not len(poses) or not np.isfinite(poses).all():
            return result
        if voxel_map is None or voxel_map.frame_id != frame_id:
            result["reason"] = "missing_map_or_frame_mismatch"
            return result
        age = float(now_s) - voxel_map.timestamp_s
        if not math.isfinite(age) or age < -1e-6 or age > self.max_age_s:
            result["reason"] = "stale_or_future_map"
            return result
        resolution = voxel_map.resolution_m
        radius = float(np.linalg.norm(np.maximum(np.abs(self.envelope.lower), np.abs(self.envelope.upper))))
        samples = [(poses[0], 0.0)]
        for start, end in zip(poses, poses[1:]):
            delta = end - start
            delta[3:] = (delta[3:]+math.pi) % (2*math.pi)-math.pi
            displacement = np.linalg.norm(delta[:3]) + radius * np.abs(delta[3:]).sum()
            steps = max(1, int(math.ceil(displacement / (resolution*.5))))
            if steps > 10000:
                result["reason"] = "trajectory_budget_exceeded"
                return result
            padding = displacement / steps
            samples.extend((start + delta*(index/steps), padding) for index in range(1, steps+1))
        for pose, padding in samples:
            occupied, unknown, support, support_intersections = self._query(pose, voxel_map, padding)
            result["checked_poses"] += 1
            result["occupied_cells"] += occupied
            result["unknown_cells"] += unknown
            result["support_cells"] += support
            result["support_body_intersections"] += support_intersections
            if occupied or unknown:
                result["reason"] = "occupied_body_volume" if occupied else "unknown_body_volume"
                return result
            if support_intersections:
                result["reason"] = "support_surface_intersects_body"
                return result
            if support and not support_valid:
                result["reason"] = "unverified_support_surface"
                return result
        result.update(safe=True, reason="observed_volume_clear",
                      minimum_clearance_lower_bound_m=self.envelope.margin_m)
        return result

    def _query(self, pose, voxel_map, padding):
        rotation = body_rotation(pose)
        half = self.envelope.half_size + self.envelope.margin_m + padding
        center = pose[:3] + rotation @ self.envelope.center
        resolution = voxel_map.resolution_m
        extent = np.abs(rotation) @ half
        lower = np.floor((center-extent) / resolution).astype(int)
        upper = np.floor((center+extent) / resolution).astype(int)
        counts = upper-lower+1
        if np.prod(counts, dtype=float) > self.max_voxels_per_pose:
            return 0, 1
        indices = np.stack(np.meshgrid(*(np.arange(lo, hi+1) for lo, hi in zip(lower, upper)),
                                     indexing="ij"), axis=-1).reshape(-1, 3)
        local = ((indices+.5)*resolution-center) @ rotation
        # A voxel intersecting the OBB must overlap all three OBB-axis slabs.
        # This conservative superset includes voxel corners and grazing contact.
        voxel_projection = resolution*.5*np.abs(rotation).sum(axis=0)
        indices = indices[np.all(np.abs(local) <= half+voxel_projection+1e-10, axis=1)]
        local = ((indices+.5)*resolution-center) @ rotation
        support_inside_body = np.all(np.abs(local) <= self.envelope.half_size+voxel_projection+1e-10,
                                     axis=1)
        if voxel_map._dense_state is not None:
            local = indices-voxel_map._dense_lower_idx
            inside = np.all((local >= 0) & (local < np.asarray(voxel_map._dense_state.shape)), axis=1)
            states = np.zeros(len(indices), dtype=np.uint8)
            if np.any(inside):
                points = local[inside]
                states[inside] = voxel_map._dense_state[points[:, 0], points[:, 1], points[:, 2]]
            support_mask = states == 3
            return (int(np.count_nonzero(states == 2)), int(np.count_nonzero(states == 0)),
                    int(np.count_nonzero(support_mask)),
                    int(np.count_nonzero(support_mask & support_inside_body)))
        cells = list(map(tuple, indices))
        occupied = sum(cell in voxel_map._occupied for cell in cells)
        support_mask = np.fromiter((cell in voxel_map._support for cell in cells), dtype=np.bool_, count=len(cells))
        support = int(np.count_nonzero(support_mask))
        support_intersections = int(np.count_nonzero(support_mask & support_inside_body))
        unknown = sum(cell not in voxel_map._occupied and cell not in voxel_map._free and
                      cell not in voxel_map._support for cell in cells)
        return occupied, unknown, support, support_intersections


class _VoxelStateView(object):
    """Read-only set-like view preserving voxel-map counting and membership."""
    def __init__(self, voxel_map, state):
        self.voxel_map = voxel_map
        self.state = state

    def __len__(self):
        return int(np.count_nonzero(self.voxel_map._dense_state == self.state))

    def __contains__(self, cell):
        index = np.asarray(cell, dtype=np.int64)-self.voxel_map._dense_lower_idx
        shape = np.asarray(self.voxel_map._dense_state.shape)
        return bool(np.all(index >= 0) and np.all(index < shape)
                    and self.voxel_map._dense_state[tuple(index)] == self.state)

    def __iter__(self):
        indices = np.argwhere(self.voxel_map._dense_state == self.state)
        return iter(map(tuple, indices+self.voxel_map._dense_lower_idx))

    def __eq__(self, other):
        return set(self) == set(other)
