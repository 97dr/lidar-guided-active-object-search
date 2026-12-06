"""Planar geometry, static occupancy-grid planning and waypoint control."""
from copy import copy
from dataclasses import dataclass
import heapq
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml


BODY_RADIUS = math.hypot(.23, .17)
TRACKING_RADIUS = .35
PLAN_RADIUS = .39
LINEAR_LIMIT = .22
ANGULAR_LIMIT = .48
STALE_AFTER = .55
BRAKING_ACCELERATION = .40


def wrap(angle):
    return (angle + np.pi) % (2*np.pi) - np.pi


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c,-s),(s,c)))


def compose(first, second):
    return np.r_[first[:2]+rotation(first[2])@second[:2], wrap(first[2]+second[2])]


def inverse(pose):
    return np.r_[-rotation(-pose[2])@pose[:2], -pose[2]]


def interpolate(first, second, fraction):
    delta = second-first
    delta[2] = wrap(delta[2])
    return first+fraction*delta


def quaternion_yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def path_length(points):
    return float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())


@dataclass
class Grid:
    occupied: np.ndarray
    resolution: float
    origin: np.ndarray

    @classmethod
    def load(cls, metadata):
        path = Path(metadata)
        config = yaml.safe_load(path.read_text())
        image = cv2.imread(str(path.parent/config['image']),cv2.IMREAD_GRAYSCALE)
        if (image is None or config['origin'][2] != 0 or config['resolution'] <= 0
                or config.get('negate',0) != 0):
            raise ValueError(f'Unsupported occupancy map {path}')
        probability = (255-image[::-1])/255
        # Unknown grayscale cells are occupied for planning.
        return cls(probability >= config['free_thresh'],float(config['resolution']),
                   np.array(config['origin'][:2],dtype=float))

    def index(self, point):
        return tuple(np.floor((point-self.origin)/self.resolution).astype(int))

    def position(self, index):
        return self.origin+(np.array(index)+.5)*self.resolution


@dataclass
class Plan:
    points: np.ndarray
    length: float


class Planner:
    """8-connected A* and conservative line-of-sight simplification."""

    def __init__(self, grid, radius=PLAN_RADIUS):
        self.grid = grid
        cell_margin = grid.resolution/math.sqrt(2)
        self.clearance = distance_transform_edt(~np.pad(grid.occupied,1,constant_values=True))[
            1:-1,1:-1]*grid.resolution-cell_margin
        self.radius = radius
        self.height,self.width = grid.occupied.shape

    def walkable(self, cell, radius=None):
        x,y = cell
        return (0 <= x < self.width and 0 <= y < self.height
                and self.clearance[y,x] >= (self.radius if radius is None else radius))

    def segment_clear(self, start, end, radius=None):
        if not np.isfinite((start,end)).all():
            return False
        start_cell,end_cell = self.grid.index(start),self.grid.index(end)
        if not self.walkable(start_cell,radius) or not self.walkable(end_cell,radius):
            return False
        count = max(1,math.ceil(np.linalg.norm(end-start)/(self.grid.resolution/4)))
        previous = start_cell
        for point in np.linspace(start,end,count+1)[1:]:
            cell = self.grid.index(point)
            if not self.walkable(cell,radius):
                return False
            if cell[0] != previous[0] and cell[1] != previous[1]:
                if not (self.walkable((cell[0],previous[1]),radius)
                        and self.walkable((previous[0],cell[1]),radius)):
                    return False
            previous = cell
        return True

    def neighbors(self, cell):
        x,y = cell
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nxt = (x+dx,y+dy)
            if self.walkable(nxt) and (not (dx and dy)
                                       or (self.walkable((x+dx,y)) and self.walkable((x,y+dy)))):
                yield nxt, math.hypot(dx,dy)

    def plan(self, start, goal):
        start,goal = np.asarray(start,dtype=float),np.asarray(goal,dtype=float)
        if not np.isfinite((start,goal)).all():
            raise ValueError('Non-finite start or goal')
        first,last = self.grid.index(start),self.grid.index(goal)
        if not self.walkable(first):
            raise ValueError('Start has insufficient clearance or is outside the map')
        if not self.walkable(last):
            raise ValueError('Goal has insufficient clearance or is outside the map')
        if self.segment_clear(start,goal):
            points = np.vstack((start,goal))
            return Plan(points,path_length(points))
        parents = {}
        scores = {first:0.}
        queue = [(math.dist(first,last),0.,first)]
        while queue:
            _,cost,cell = heapq.heappop(queue)
            if cost != scores[cell]:
                continue
            if cell == last:
                break
            for nxt, step in self.neighbors(cell):
                candidate = cost+step
                if candidate < scores.get(nxt,math.inf):
                    scores[nxt] = candidate
                    parents[nxt] = cell
                    heapq.heappush(queue,(candidate+math.dist(nxt,last),candidate,nxt))
        else:
            raise ValueError('Goal is unreachable')
        cells = [last]
        while cells[-1] != first:
            cells.append(parents[cells[-1]])
        raw = [start,*[self.grid.position(cell) for cell in reversed(cells)],goal]
        points = [raw[0]]
        anchor = 0
        while anchor < len(raw)-1:
            reached = next(i for i in range(len(raw)-1,anchor,-1)
                           if self.segment_clear(raw[anchor],raw[i]))
            points.append(raw[reached])
            anchor = reached
        array = np.array(points)
        return Plan(array,path_length(array))


class LiveRoutes:
    """Plan with measured obstacle clearance and a bounded, outward-only start connector."""

    def __init__(self, planner, hits):
        self.static = planner
        self.hits = np.asarray(hits).reshape(-1, 2)
        self.graph = planner
        grid = planner.grid
        if len(self.hits):
            y, x = np.indices(grid.occupied.shape)
            xy = grid.origin + (np.stack((x, y), axis=-1) + .5) * grid.resolution
            walkable = planner.clearance >= planner.radius
            for hit in self.hits:
                walkable &= np.sum((xy - hit)**2, axis=2) >= (planner.radius + .10)**2
            self.graph = copy(planner)
            self.graph.clearance = np.where(walkable, planner.clearance, 0.)

    def connectors(self, start):
        start = np.asarray(start)
        x, y = self.static.grid.index(start)
        if not self.static.walkable((x, y)):
            return []
        margin = self.static.radius + .10
        separation = np.linalg.norm(self.hits - start, axis=1)
        if np.any(separation < BODY_RADIUS + .055):
            return []
        escaping = separation < margin
        radius = .40 if escaping.any() or not self.graph.walkable((x, y)) else self.static.grid.resolution * 1.55
        steps = math.ceil(radius / self.static.grid.resolution) + 1
        choices = []
        for cy in range(y - steps, y + steps + 1):
            for cx in range(x - steps, x + steps + 1):
                if not self.graph.walkable((cx, cy)):
                    continue
                point = self.static.grid.position((cx, cy))
                delta = point - start
                length = np.linalg.norm(delta)
                if length > radius or not self.static.segment_clear(start, point):
                    continue
                # Every hit already inside the margin must get farther away along the entire segment.
                from_hits = start - self.hits
                if np.any((from_hits @ delta)[escaping] < 0.):
                    continue
                fraction = np.clip(-(from_hits @ delta) / max(length**2, 1e-12), 0., 1.)
                closest = np.linalg.norm(from_hits + fraction[:, None] * delta, axis=1)
                if np.any(closest[~escaping] < margin):
                    continue
                choices.append(((cx, cy), float(length)))
        return sorted(choices, key=lambda option: option[1])

    def plan(self, start, goal, departure_yaw=None):
        if not len(self.hits):
            return self.static.plan(start, goal)
        if not self.graph.walkable(self.graph.grid.index(goal)):
            raise ValueError('Live goal has insufficient clearance')
        choices = self.connectors(start)
        if departure_yaw is not None and np.any(np.linalg.norm(self.hits - start, axis=1) < self.static.radius + .10):
            def departure_rank(choice):
                direction = self.static.grid.position(choice[0]) - start
                angular = math.atan2(direction[1], direction[0]) - departure_yaw
                return abs(math.sin(angular)), choice[1]

            choices.sort(key=departure_rank)
        for cell, _ in choices:
            try:
                suffix = self.graph.plan(self.graph.grid.position(cell), goal)
            except ValueError:
                continue
            points = np.vstack((start, suffix.points))
            return Plan(points, path_length(points))
        raise ValueError('No safe route from current pose around live obstacles')


def scan_points(scan, stride=1):
    distance = np.asarray(scan.ranges)[::stride]
    bearing = scan.angle_min+scan.angle_increment*np.arange(0,len(scan.ranges),stride)
    valid = (distance >= scan.range_min) & (distance < scan.range_max) & np.isfinite(distance)
    return distance[valid,None]*np.column_stack((np.cos(bearing[valid]),np.sin(bearing[valid])))


def stopping_clear(points, linear, turning, reaction=.55):
    """Check the circular swept footprint for a stop from the current command."""
    if not len(points):
        return False
    distance = linear*reaction + math.copysign(linear**2/(2*BRAKING_ACCELERATION),linear)
    center_x = np.clip(points[:,0],min(0.,distance),max(0.,distance))
    radius = BODY_RADIUS + (.045 if turning else .035)
    return bool(np.all((points[:,0]-center_x)**2 + points[:,1]**2 >= radius**2))


class Follower:
    WAYPOINT_TOLERANCE = .035
    GOAL_TOLERANCE = .060
    HEADING_TOLERANCE = .045

    def __init__(self, plan, yaw, now, reverse_first=False):
        self.points = plan.points
        self.final_yaw = yaw
        self.reverse_first = reverse_first
        self.index = 1
        self.aligning = False
        self.best = math.inf
        self.progress_time = now

    def command(self, pose, now):
        delta = self.points[self.index]-pose[:2]
        distance = np.linalg.norm(delta)
        if distance < self.WAYPOINT_TOLERANCE and self.index < len(self.points)-1:
            self.index += 1
            self.best = math.inf
            delta = self.points[self.index]-pose[:2]
            distance = np.linalg.norm(delta)
        if self.index == len(self.points)-1:
            if self.aligning and distance > self.GOAL_TOLERANCE+.025:
                self.aligning = False
                self.best = math.inf
            elif not self.aligning and distance < self.GOAL_TOLERANCE:
                self.aligning = True
                self.best = math.inf
        heading = self.final_yaw if self.aligning else math.atan2(delta[1],delta[0])
        reversing = self.reverse_first and self.index == 1 and not self.aligning
        if reversing:
            heading += math.pi
        error = wrap(heading-pose[2])
        if self.aligning and abs(error) <= self.HEADING_TOLERANCE:
            return 0.,0.,True
        progress = abs(error) if self.aligning else distance + .22*abs(error)
        if progress < self.best-.009:
            self.best, self.progress_time = progress, now
        elif now-self.progress_time > 6:
            raise ValueError('No waypoint or heading progress')
        angular = float(np.clip(2.4*error,-ANGULAR_LIMIT,ANGULAR_LIMIT))
        limit = min(LINEAR_LIMIT,.95*distance)
        linear = limit*max(0.,1-abs(error)/.23) if not self.aligning else 0.
        return (-min(linear, .12) if reversing else linear),angular,False
