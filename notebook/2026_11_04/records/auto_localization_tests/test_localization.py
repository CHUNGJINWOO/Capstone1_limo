import math
from types import SimpleNamespace as NS

import pytest

from limo_auto_mapping.localization import (
    MapMatcher, StablePose, close_pose, covariance_ok, planar_pose,
)
from limo_auto_mapping.resume import localization_config, validate_inputs


def pose(x=0., y=0., theta=0.):
    return NS(position=NS(x=x, y=y), orientation=NS(
        x=0., y=0., z=math.sin(theta/2), w=math.cos(theta/2)))


def room():
    n = 100
    return NS(header=NS(frame_id='map'), info=NS(width=n, height=n, resolution=.1,
              origin=pose()), data=[100 if x in (0, n-1) or y in (0, n-1) else 0
                                    for y in range(n) for x in range(n)])


def scan_for_room(robot=(5., 5., 0.), laser=(0., 0., 0.)):
    c, s = math.cos(robot[2]), math.sin(robot[2])
    x, y = robot[0]+c*laser[0]-s*laser[1], robot[1]+s*laser[0]+c*laser[1]
    ranges = []
    for i in range(360):
        t = -math.pi+i*math.pi/180+robot[2]+laser[2]
        dx, dy = math.cos(t), math.sin(t)
        candidates = []
        if abs(dx) > 1e-8:
            candidates += [(v-x)/dx for v in (.05, 9.95) if (v-x)/dx > 0]
        if abs(dy) > 1e-8:
            candidates += [(v-y)/dy for v in (.05, 9.95) if (v-y)/dy > 0]
        ranges.append(min(candidates))
    return NS(angle_min=-math.pi, angle_increment=math.pi/180,
              range_min=.05, range_max=12., ranges=ranges)


def test_match_includes_laser_offset_and_rotation():
    robot, laser = (4., 6., .5), (.2, -.1, .3)
    result = MapMatcher(room()).score(robot, scan_for_room(robot, laser), laser)
    assert result.beams >= 100 and result.hit_ratio > .95
    assert result.known_ratio == 1 and result.blocked_ratio < .05 and result.sectors >= 6
    wrong = MapMatcher(room()).score((5., 5., .5), scan_for_room(robot, laser), laser)
    assert wrong.hit_ratio < .75


def test_walls_inside_ray_and_unknown_are_not_approved():
    grid = room()
    for y in range(1, 99):
        grid.data[y*100+70] = 100
    result = MapMatcher(grid).score((5., 5., 0.), scan_for_room(), (0., 0., 0.))
    assert result.hit_ratio > .95 and result.blocked_ratio > .1
    for y in range(1, 99):
        for x in range(60, 95):
            grid.data[y*100+x] = -1
    result = MapMatcher(grid).score((5., 5., 0.), scan_for_room(), (0., 0., 0.))
    assert result.known_ratio < 1.


def test_unknown_robot_center_and_invalid_ranges_fail():
    grid = room()
    grid.data[50*100+50] = -1
    assert MapMatcher(grid).score((5., 5., 0.), scan_for_room(), (0., 0., 0.)).beams == 0
    scan = scan_for_room()
    scan.ranges = [float('inf')]*360
    assert MapMatcher(room()).score((5., 5., 0.), scan, (0., 0., 0.)).beams == 0


def test_covariance_includes_correlation_and_invalid_values():
    cov = [0.]*36
    cov[0] = cov[7] = .03
    cov[35] = .01
    assert covariance_ok(cov, .2, .15)
    cov[1] = cov[6] = .02
    assert not covariance_ok(cov, .2, .15)  # max eigenvalue=.05 > .04
    cov[1] = float('nan')
    assert not covariance_ok(cov, .2, .15)


def test_stability_requires_distinct_stamps_and_resets_on_bad_observation():
    stable = StablePose(seconds=2., samples=3)
    assert not stable.observe(0, 10, (0, 0, 0), True)
    assert not stable.observe(5, 10, (0, 0, 0), True)
    assert not stable.observe(6, 11, (0, 0, 0), True)
    assert stable.observe(7, 12, (0, 0, 0), True)
    assert not stable.observe(8, 13, (0, 0, 0), False)
    assert not stable.observe(9, 14, (0, 0, 0), True)
    assert not stable.observe(10, 15, (2, 0, 0), True)
    assert len(stable.history) == 1


def test_angles_wrap_but_invalid_or_nonplanar_pose_rejected():
    assert close_pose((0, 0, math.pi-.01), (0, 0, -math.pi+.01))
    p = pose()
    p.orientation.w = 0
    with pytest.raises(ValueError):
        planar_pose(p)
    p.orientation.x, p.orientation.w = math.sin(.1), math.cos(.1)
    with pytest.raises(ValueError):
        planar_pose(p)


def test_saved_pair_and_yaml_validation(tmp_path):
    prefix = tmp_path/'C103'
    with pytest.raises(ValueError):
        validate_inputs(str(prefix), '')
    for ext in ('.posegraph', '.data'):
        prefix.with_suffix(ext).write_text('mock')
    prefix.with_suffix('.yaml').write_text('image: C103.pgm\n')
    with pytest.raises(ValueError):
        validate_inputs(str(prefix), '')
    prefix.with_suffix('.pgm').write_text('mock image, not a map')
    assert validate_inputs(str(prefix), '') == (prefix, prefix.with_suffix('.yaml'))
    prefix.with_suffix('.data').write_text('')
    with pytest.raises(ValueError):
        validate_inputs(str(prefix), '')


def test_localization_does_not_edit_source_or_seed_zero_pose(tmp_path):
    config = tmp_path/'params.yaml'
    config.write_text('amcl:\n  ros__parameters:\n    global_frame_id: map\n    odom_frame_id: odom\n    base_frame_id: base_link\n')
    before = config.read_bytes()
    params = localization_config(config, False)['amcl']['ros__parameters']
    assert config.read_bytes() == before
    assert params['set_initial_pose'] is False and params['always_reset_initial_pose'] is True
    assert params['tf_broadcast'] is True
    assert params['save_pose_rate'] == -1.0  # Humble divides 1/rate; zero breaks configure.


def test_local_refinement_improves_pose_without_leaving_global_candidate_region():
    matcher = MapMatcher(room())
    actual, laser = (4., 6., .5), (.2, -.1, .3)
    scan = scan_for_room(actual, laser)
    start = (4.15, 5.85, .54)
    before = matcher.score(start, scan, laser)
    refined = matcher.refine_pose(start, scan, laser)
    after = matcher.score(refined, scan, laser)
    assert close_pose(start, refined, .30, .15)
    assert after.hit_ratio > before.hit_ratio and after.hit_ratio >= .75
    assert after.blocked_ratio <= .05
