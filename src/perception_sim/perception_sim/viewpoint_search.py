"""Bayesian observation events and shared fixed, nearest, and NBV policies."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .navigation import Planner, wrap
from .search_geometry import segment_blocked


POLICIES = ('fixed', 'nearest', 'nbv')
CANDIDATE_SPACING = .65
HEADING_COUNT = 8
SETTLE_SEPARATION = .18


class TargetBelief:
    def __init__(self, hypotheses, outside_prior=.15):
        if not len(hypotheses) or not 0. < outside_prior < 1.:
            raise ValueError('Expected hypotheses and a nonzero outside prior below one')
        self.hypotheses = hypotheses
        self.mass = np.r_[np.full(len(hypotheses), (1. - outside_prior) / len(hypotheses)),
                          outside_prior]

    @property
    def entropy(self):
        nonzero = self.mass[self.mass > 0.]
        return float(-np.sum(nonzero * np.log(nonzero)))

    def update(self, outcome, q=None, position=None):
        if outcome not in ('negative', 'confirmed'):
            return False
        if outcome == 'negative':
            if q is None or q.shape != self.mass.shape or not np.isfinite(q).all():
                raise ValueError('Expected one finite likelihood per hypothesis')
            if np.any((q < 0.) | (q > 1.)) or q[-1] != 0.:
                raise ValueError('Invalid detection probability')
            likelihood = 1. - q
        else:
            if position is None or not np.isfinite(position).all():
                raise ValueError('Confirmed detection requires a finite position')
            distance = (self.hypotheses - position) / np.array((.16, .16, .07))
            association = np.exp(-.5 * np.sum(distance**2, axis=1))
            # The geometric prediction is conservative, especially around thin
            # openings. A separately confirmed measurement can contradict it.
            outside = .008 + .15 * (1. - association.max())**4
            likelihood = np.r_[.008 + .992 * association, outside]
        weighted = self.mass * likelihood
        self.mass = weighted / weighted.sum()
        return True


@dataclass(frozen=True)
class Frame:
    stamp: float
    state: str
    confidence: float
    position: np.ndarray | None = None


def observation_event(frames):
    """Resolve one settled camera window, without treating repeated frames as trials."""
    distinct = {frame.stamp: frame for frame in frames}
    ordered = sorted(distinct.values(), key=lambda item: item.stamp)
    positives = [frame for frame in ordered if frame.state == 'detected'
                 and frame.confidence >= .35 and frame.position is not None]
    for i, first in enumerate(positives):
        for second in positives[i + 1:]:
            if (second.stamp - first.stamp >= SETTLE_SEPARATION
                    and np.linalg.norm(second.position - first.position) <= .12):
                return 'confirmed', (first.position + second.position) / 2, second.stamp
    if (len(ordered) >= 3 and ordered[-1].stamp - ordered[0].stamp >= .20
            and all(frame.state == 'negative' for frame in ordered)):
        return 'negative', None, ordered[len(ordered) // 2].stamp
    return 'invalid', None, None


def moving_detection(frames, now_ns, goal_start_ns, failed_positions):
    """Require two distinct, fresh and position-consistent positive captures."""
    latest = {frame.stamp: frame for frame in frames if
              max(goal_start_ns, now_ns - 500_000_000) <= round(frame.stamp * 1e9) <= now_ns
              and frame.state == 'detected' and frame.confidence >= .35
              and frame.position is not None
              and all(np.linalg.norm(frame.position - point) > .35 for point in failed_positions)}
    ordered = sorted(latest.values(), key=lambda frame: frame.stamp)
    for index, first in enumerate(ordered):
        for second in ordered[index + 1:]:
            if second.stamp - first.stamp >= .075 and np.linalg.norm(first.position - second.position) <= .12:
                return first, second
    return None


def verify_moving_detection(frames):
    """Confirm a settled positive, or require sustained, tighter spatial consensus."""
    outcome, point, stamp = observation_event(frames)
    if outcome == 'confirmed':
        return outcome, point, stamp, 'standard'
    usable = {frame.stamp: frame for frame in frames if frame.state == 'detected'
              and frame.confidence >= .30 and frame.position is not None}
    ordered = sorted(usable.values(), key=lambda frame: frame.stamp)
    for index, first in enumerate(ordered):
        group = [first]
        for frame in ordered[index + 1:]:
            if (frame.stamp - group[-1].stamp >= .075
                    and all(np.linalg.norm(frame.position - member.position) <= .08 for member in group)):
                group.append(frame)
        if len(group) >= 4 and group[-1].stamp - first.stamp >= .35:
            return 'confirmed', np.mean([frame.position for frame in group], axis=0), group[-1].stamp, 'sustained'
    return 'unconfirmed', None, None, None


def observer_ready(frames, clock_ns, after):
    """Wait for a usable capture and a receipt after a readiness barrier."""
    return any(receipt >= after and capture > 0 and 0 <= clock_ns - capture <= 500_000_000
               and state in ('negative', 'detected')
               for capture, receipt, state, _ in reversed(frames))


def limit_reason(attempts, budget, elapsed, time_budget):
    if elapsed >= time_budget:
        return 'time_budget'
    if attempts >= budget:
        return 'viewpoint_budget'
    return None


@dataclass(frozen=True)
class Candidates:
    poses: np.ndarray
    cells: np.ndarray
    fixed_order: np.ndarray

    @classmethod
    def sample(cls, planner, spacing=CANDIDATE_SPACING):
        grid = planner.grid
        step = max(1, round(spacing / grid.resolution))
        centers = []
        for y in range(step // 2, planner.height, step):
            row = [(x, y) for x in range(step // 2, planner.width, step)
                   if planner.walkable((x, y), radius=planner.radius + .055)]
            centers.extend(row)
        if not centers:
            raise ValueError('No observation poses fit the footprint and clearance map')
        cells = np.asarray(centers)
        xy = np.asarray([grid.position(cell) for cell in centers])
        poses = np.column_stack((np.repeat(xy, HEADING_COUNT, axis=0),
                                 np.tile(np.arange(HEADING_COUNT) * 2 * np.pi / HEADING_COUNT, len(xy))))
        poses[:, 2] = wrap(poses[:, 2])
        # Predefined lawnmower positions and clockwise heading order in each position.
        order = sorted(range(len(cells)), key=lambda i: (
            cells[i, 1], cells[i, 0] if (cells[i, 1] // step) % 2 == 0 else -cells[i, 0]))
        sequence = (np.asarray(order)[:, None] * HEADING_COUNT + np.arange(HEADING_COUNT)).ravel()
        return cls(poses, cells, sequence)

    def coverage_sweep(self, likelihood, start):
        """Rotate the fixed serpentine route to its closest station and scan in passes."""
        stations = self.fixed_order[::HEADING_COUNT] // HEADING_COUNT
        centers = self.poses[stations * HEADING_COUNT, :2]
        first = np.argmin(np.linalg.norm(centers - start, axis=1))
        stations = np.roll(stations, -int(first))
        ids = stations[:, None] * HEADING_COUNT + np.arange(HEADING_COUNT)
        # Give every station one useful static view before spending more headings there.
        head_order = np.argsort(-likelihood[ids].sum(axis=2), axis=1, kind='stable')
        order = np.take_along_axis(ids, head_order, axis=1).T.ravel()
        return Candidates(self.poses, self.cells, order)

    def novel(self, pose):
        return ~((np.linalg.norm(self.poses[:, :2] - pose[:2], axis=1) < .21)
                 & (np.abs(wrap(self.poses[:, 2] - pose[2])) < .36))


class TravelField:
    """One multi-goal Dijkstra traversal using Phase 4A's grid and corner rules."""

    def __init__(self, planner: Planner):
        self.planner = planner
        y, x = np.indices(planner.clearance.shape)
        self.xy = planner.grid.origin + (np.stack((x, y), axis=-1) + .5) * planner.grid.resolution
        self.static = planner.clearance >= planner.radius
        self.graph = self.make_graph(self.static)

    def make_graph(self, walkable):
        height, width = walkable.shape
        rows, columns, weights = [], [], []
        y, x = np.nonzero(walkable)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nx, ny = x + dx, y + dy
            inside = (0 <= nx) & (nx < width) & (0 <= ny) & (ny < height)
            sx, sy, nx, ny = x[inside], y[inside], nx[inside], ny[inside]
            valid = walkable[ny, nx] & walkable[sy, nx] & walkable[ny, sx]
            rows.append((sy * width + sx)[valid])
            columns.append((ny * width + nx)[valid])
            distance = math.hypot(dx, dy) * self.planner.grid.resolution
            weights.append(np.full(np.count_nonzero(valid), distance))
        return csr_matrix((np.concatenate(weights), (np.concatenate(rows), np.concatenate(columns))),
                          shape=(height * width, height * width))

    def walkable(self, hits):
        if not len(hits):
            return self.static
        walkable = self.static.copy()
        radius = self.planner.radius + .10
        for hit in hits:
            walkable &= np.sum((self.xy - hit)**2, axis=2) >= radius**2
        return walkable

    def costs(self, start, cells, hits, live_routes=None):
        planner = self.planner
        x, y = planner.grid.index(start)
        walkable = (self.walkable(hits) if live_routes is None
                    else live_routes.graph.clearance >= planner.radius)
        if live_routes is None and (not planner.walkable((x, y)) or not walkable[y, x]):
            return np.full(len(cells) * HEADING_COUNT, np.inf)
        graph = self.graph if walkable is self.static else self.make_graph(walkable)
        width, height = planner.width, planner.height
        # Attach a continuous start to nearby visible cell centers. Using only
        # its containing cell changes the modeled route abruptly at grid lines.
        connectors, lengths = [], []
        if live_routes is not None:
            for (cx, cy), distance in live_routes.connectors(start):
                connectors.append(cy * width + cx)
                lengths.append(distance)
        for cy in (() if live_routes is not None else range(max(0, y - 1), min(height, y + 2))):
            for cx in range(max(0, x - 1), min(width, x + 2)):
                if not walkable[cy, cx]:
                    continue
                point = planner.grid.position((cx, cy))
                distance = np.linalg.norm(point - start)
                if (distance <= 1.55 * planner.grid.resolution
                        and planner.segment_clear(start, point)
                        and self.path_clear(np.vstack((start, point)), hits)):
                    connectors.append(cy * width + cx)
                    lengths.append(distance)
        count = graph.shape[0]
        extended = csr_matrix((
            np.concatenate((graph.data, lengths)),
            np.concatenate((graph.indices, connectors)).astype(graph.indices.dtype, copy=False),
            np.r_[graph.indptr, graph.indptr[-1] + len(connectors)],
        ), shape=(count + 1, count + 1))
        costs = dijkstra(extended, indices=count)
        return np.repeat(costs[cells[:, 1] * width + cells[:, 0]], HEADING_COUNT)

    def path_clear(self, points, hits):
        """Guard the exact shared A* route the controller will reproduce on its static map."""
        if not len(hits):
            return True
        radius = self.planner.radius + .10
        for start, end in zip(points, points[1:]):
            direction = end - start
            length2 = direction @ direction
            fraction = np.clip((hits - start) @ direction / max(length2, 1e-8), 0., 1.)
            if np.any(np.linalg.norm(hits - (start + fraction[:, None] * direction), axis=1) < radius):
                return False
        return True


class ScanEvidence:
    """Short-lived returns inconsistent with the known LiDAR-height collision slice."""

    def __init__(self, lidar_grid):
        self.grid = lidar_grid
        self.distance = distance_transform_edt(~lidar_grid.occupied) * lidar_grid.resolution

    def extra_returns(self, points):
        if len(points) < 2:
            return np.empty((0, 2))
        xy = np.floor((points - self.grid.origin) / self.grid.resolution).astype(int)
        x, y = xy.T
        shape = self.distance.shape
        valid = (x >= 0) & (x < shape[1]) & (y >= 0) & (y < shape[0])
        clear = np.zeros(len(points), dtype=bool)
        clear[valid] = self.distance[y[valid], x[valid]] > .17
        adjacent = (np.linalg.norm(np.diff(points, axis=0), axis=1) < .13)
        supported = np.r_[False, adjacent] | np.r_[adjacent, False]
        return points[clear & supported]

    @staticmethod
    def confirmed(recent):
        if len(recent) < 2 or not all(len(points) for points in recent[-2:]):
            return np.empty((0, 2))
        older, latest = recent[-2:]
        distances = np.linalg.norm(latest[:, None, :] - older[None, :, :], axis=2)
        consistent = latest[np.any(distances <= .14, axis=1)]
        # Coalesce dense rays into bounded, 15 cm buckets without moving measured centers.
        cells = np.floor(consistent / .15)
        _, first = np.unique(cells, axis=0, return_index=True)
        return consistent[first][:48]


def lidar_clears_hits(hits, scans):
    """Require two scans to see free space beyond a remembered return."""
    cleared = np.ones(len(hits), dtype=bool)
    if len(scans) < 2:
        return np.zeros(len(hits), dtype=bool)
    for origin, points in scans[-2:]:
        points = points - origin
        prior = hits - origin
        observed_range = np.linalg.norm(points, axis=1)
        expected_range = np.linalg.norm(prior, axis=1)
        angle = np.arctan2(points[:, 1], points[:, 0])
        expected = np.arctan2(prior[:, 1], prior[:, 0])
        close = np.abs(wrap(angle[None, :] - expected[:, None])) <= .035
        farther = observed_range[None, :] > expected_range[:, None] + .13
        cleared &= (close.sum(axis=1) >= 2) & np.all(~close | farther, axis=1)
    return cleared


def live_visibility(q, scene, eye, hits):
    """Suppress only camera rays crossing a short patch at the measured LiDAR height."""
    visible = np.flatnonzero(q[:-1] > 0.)
    if not len(hits) or not len(visible):
        return q
    centers = np.column_stack((hits, np.full(len(hits), scene.base_height + .16)))
    extent = np.array((.085, .085, .045))
    blocked = segment_blocked(eye, scene.hypotheses[visible], centers - extent, centers + extent)
    result = q.copy()
    result[visible[blocked]] = 0.
    return result


def rank_choices(policy, candidates, costs, probabilities, weight, heading):
    if policy not in POLICIES or not math.isfinite(weight) or weight < 0:
        raise ValueError('Invalid policy or travel weight')
    finite = np.flatnonzero(np.isfinite(costs))
    turns = np.abs(wrap(candidates.poses[:, 2] - heading))
    utility = np.where(np.isfinite(costs), probabilities - weight * np.where(
        np.isfinite(costs), costs, 0.), -np.inf)
    if policy == 'fixed':
        return candidates.fixed_order[np.isfinite(costs[candidates.fixed_order])], utility
    primary = -utility if policy == 'nbv' else costs
    return finite[np.lexsort((finite, turns[finite], primary[finite]))], utility


def fresh_recovery_scan(now_ns, blocked_ns, recent_hits):
    """Require two post-block, transformed scans and time for old evidence to expire."""
    return now_ns - blocked_ns >= 900_000_000 and len({
        stamp for stamp, _ in recent_hits
        if blocked_ns < stamp <= now_ns and now_ns - stamp <= 600_000_000
    }) >= 2
