import math
from pathlib import Path

import numpy as np
import pytest

from perception_sim.navigation import (
    Follower, Grid, Planner, compose, interpolate, inverse, stopping_clear,
)
from perception_sim.scan_localization import ScanMatcher


def grid_with_border(size=30):
    occupied = np.zeros((size,size),dtype=bool)
    occupied[[0,-1],:] = True
    occupied[:,[0,-1]] = True
    return Grid(occupied,.1,np.array([0.,0.]))


def test_se2_relative_transforms_and_interpolation():
    first = np.array([2.,1.,math.pi/2])
    delta = np.array([.50,.20,-.3])
    estimate = compose(first,delta)
    assert np.allclose(estimate,[1.80,1.50,math.pi/2-.3])
    assert np.allclose(compose(inverse(first),estimate),delta)
    joined = interpolate(np.array([0.,0.,3.1]),np.array([2.,0.,-3.1]),.5)
    assert np.allclose(joined,[1.,0.,math.pi])


def test_planner_routes_around_obstacle_and_simplifies_safely():
    room = grid_with_border()
    room.occupied[4:20,14] = True
    planner = Planner(room,radius=.14)
    start,goal = np.array([.55,.85]),np.array([2.45,.85])
    plan = planner.plan(start,goal)
    assert plan.length > np.linalg.norm(goal-start)+.4
    assert np.allclose(plan.points[[0,-1]],[start,goal])
    assert all(planner.segment_clear(a,b) for a,b in zip(plan.points,plan.points[1:]))


def test_diagonal_corner_cutting_and_disconnected_goal():
    room = grid_with_border(7)
    room.occupied[1:6,3] = True
    planner = Planner(room,radius=0.)
    with pytest.raises(ValueError,match='unreachable'):
        planner.plan([.15,.15],[.45,.45])
    with pytest.raises(ValueError,match='Goal has insufficient'):
        planner.plan([.15,.15],[.35,.35])
    room.occupied[3,3] = False
    room.occupied[2,4] = True
    planner = Planner(room,radius=0.)
    assert not planner.segment_clear(np.array([.35,.35]),np.array([.45,.25]))
    assert (4,2) not in dict(planner.neighbors((3,3)))
    with pytest.raises(ValueError, match='Non-finite'):
        planner.plan([.15,.15],[np.nan,.35])


def test_follower_only_moves_when_aligned_and_stops_at_final_heading():
    room = grid_with_border()
    plan = Planner(room,radius=.1).plan([.5,.5],[1.,.5])
    follow = Follower(plan,math.pi/2,0.)
    linear,angular,reached = follow.command(np.array([.5,.5,-1.]),.1)
    assert linear == 0 and angular > 0 and not reached
    linear,angular,reached = follow.command(np.array([.5,.5,0.]),.2)
    assert linear > 0 and angular == 0 and not reached
    assert follow.command(np.array([1.,.5,0.]),.3)[0] == 0
    assert follow.command(np.array([1.,.5,math.pi/2]),.4) == (0.,0.,True)
    stuck = Follower(plan,0.,0.)
    stuck.command(np.array([.5,.5,0.]),0.)
    with pytest.raises(ValueError,match='progress'):
        stuck.command(np.array([.5,.5,0.]),6.01)


def test_lidar_swept_envelope_escalates_with_speed_and_checks_turns():
    assert stopping_clear(np.array([[.43,0.],[0.,.38]]),0.,True)
    assert not stopping_clear(np.array([[.43,0.]]),.22,False)
    assert not stopping_clear(np.array([[-.43,0.]]),-.22,False)
    assert not stopping_clear(np.array([[0.,.30]]),0.,True)
    assert not stopping_clear(np.empty((0,2)),.1,False)


def test_scan_match_corrects_seed_error_with_wall_measurements():
    room = grid_with_border(80)
    room.occupied[:,:] = False
    room.occupied[[2,-3],2:-2] = True
    room.occupied[2:-2,[2,-3]] = True
    true = np.array([3.45,3.85,.45])
    wall = room.occupied.nonzero()
    world = room.origin+(np.column_stack(wall[::-1])+.5)*room.resolution
    delta = world-true[:2]
    c,s = math.cos(true[2]),math.sin(true[2])
    points = delta@np.array([[c,-s],[s,c]])
    result = ScanMatcher(room).match(points[::2],true+np.array([.055,-.045,.077]))
    assert result is not None and result.inliers>.9
    assert np.linalg.norm(result.pose[:2]-true[:2])<.025
    assert abs(result.pose[2]-true[2])<.022
    assert ScanMatcher(room).match(points[:10],true) is None


def test_enhanced_prior_disconnected_space_under_table():
    maps = Path(__file__).resolve().parents[1]/'maps'
    planner = Planner(Grid.load(maps/'enhanced_residential.yaml'))
    assert planner.plan([0.,0.],[2.15,1.82]).length > 2.82
    with pytest.raises(ValueError,match='unreachable'):
        planner.plan([0.,0.],[2.075,-2.025])
