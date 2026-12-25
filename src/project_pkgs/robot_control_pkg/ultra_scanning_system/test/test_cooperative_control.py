"""No participants on the ROS graph. Test the installed V5 math and guard logic."""
from dataclasses import replace
from math import nan, radians
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import PoseStamped

from ultra_scanning_system.asm_ee_command_math import (
    compose_transform, invert_transform,
)
from ultra_scanning_system.cooperative_control import (
    CooperativeControl, Settings, Trip, distance, sensor_tip, tip_moment, tool_tip,
)
from ultra_scanning_system.cooperative_scan import Feedback
from ur5_rtde_control.cooperative_servo import ServoGuard


PLAN = ((.2, -.3, .5), (.5, .5, .5, .5))
ZERO = (0.,)*6
JOINTS = (.05, 0., 0.)


def force(f, j=JOINTS, side=0.):
    (x, y, z), _ = sensor_tip(*j)
    return (side, 0., -f, -y*f, x*f+z*side, -y*side)


def seated(**kwargs):
    c = CooperativeControl(Settings(**kwargs))
    for phase in ('approach', 'pre_contact'):
        c.step(phase, .005, PLAN, JOINTS, ZERO, 0.)
    j = (.039, 0., 0.)
    for _ in range(10):
        c.step('contact_settle', .005, PLAN, j, force(25., j), 25.)
    return c


@pytest.mark.parametrize('j', [JOINTS, (.0498, .024, -.032), (.05, -.06, .03)])
def test_initial_fk_inverse_and_moment(j):
    c = CooperativeControl(Settings())
    o = c.step('approach', .005, PLAN, j, ZERO, 0.)
    expected = compose_transform(PLAN, invert_transform(tool_tip(*j)))
    assert distance(o.tool, expected) == pytest.approx((0., 0.), abs=1.e-7)
    assert tip_moment(j, force(25., j, 7.)) == pytest.approx((0., 0., 0.), abs=1.e-9)


@pytest.mark.parametrize('sign', [1, -1])
def test_ry_recenters_in_plan_frame(sign):
    c = seated()
    j = (.039, 0., sign*.06)
    for _ in range(300):
        o = c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)
    rel = compose_transform(invert_transform(PLAN), compose_transform(o.tool, tool_tip(*JOINTS)))
    assert o.correction[0] == 0.
    assert 0. < o.correction[1]*sign <= c.c.center_speed*1.5
    assert rel[1][1]*sign > 0.


@pytest.mark.parametrize('delta', [-.016, .005, .016])
def test_rx_tracks_probe_orientation_with_nonzero_ry(delta):
    c = CooperativeControl(Settings(center_x=.003))
    home = (.05, .012, -.009)
    for phase in ('approach', 'pre_contact'):
        c.step(phase, .005, PLAN, home, ZERO, 0.)
    j = (.046, home[1]+delta, .03)
    for _ in range(100):
        o = c.step('contact_settle', .005, PLAN, j, force(15., j), 15.)
    assert o.correction == (0., 0.)
    for i in range(600):
        prev = o
        o = c.step('contact_scan', .005, PLAN, j, force(15., j), 15.)
        assert abs(o.correction[0]-prev.correction[0]) <= c.c.rx_track_speed*.005+1.e-12
        if i == 0:
            assert abs(o.correction[0]) == pytest.approx(radians(.005))
    assert o.correction[0] == pytest.approx(-delta)
    assert o.correction[1] > 0.
    # Compose back through both joints at the commanded slide reference.
    tip = compose_transform(o.tool, tool_tip(c.c.free_slide-o.reference, *j[1:]))
    pos, rot = compose_transform(invert_transform(PLAN), tip)
    assert pos == pytest.approx((0., 0., o.offset), abs=1.e-8)
    assert (rot[0], rot[2]) == pytest.approx((0., 0.), abs=1.e-8)
    assert rot[1] > 0.  # the remaining relative rotation is Ry alone


def test_rx_target_reverses_and_freezes_on_retract():
    c = seated(rx_track_limit=radians(2.))
    for angle, expected in ((.06, -radians(2.)), (-.06, radians(2.)), (0., 0.)):
        j = (.039, angle, 0.)
        for _ in range(1800):
            o = c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)
        assert o.correction[0] == pytest.approx(expected, abs=1.e-8)
        if angle < 0.:
            before = o.correction
            for _ in range(100):
                o = c.step('contact_scan', .005, PLAN, JOINTS, force(25., JOINTS, 10.), 25.)
            assert o.limited and o.correction == before
    j = (.039, .01, 0.)
    o = c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)
    r = c.step('retract', .005, PLAN, JOINTS, ZERO, 0.)
    assert r.correction == o.correction and r.tool == o.tool


def test_z_direction_initial_inhibition_filter_and_freeze():
    c = seated()
    j = (.039, 0., 0.)
    for _ in range(500):
        o = c.step('contact_scan', .005, PLAN, j, force(25.), 25.)
    base = o.reference
    for _ in range(5):
        o = c.step('contact_scan', .005, PLAN, (.037, 0., 0.), force(36.), 25.)
        assert o.reference == base and o.speed < 0.
    o = c.step('contact_scan', .005, PLAN, j, force(10.), 25.)
    assert o.reference == base and abs(o.speed) <= .01
    for _ in range(12):
        o = c.step('contact_scan', .005, PLAN, j, force(17.), 25.)
    assert o.speed > 0.


PHASES = ('approach', 'pre_contact', 'contact_settle', 'contact_scan', 'retract')


@pytest.mark.parametrize('phase', PHASES)
def test_common_tip_moment_threshold(phase):
    c = CooperativeControl(Settings())
    assert c.c.moment_warn == 5. and c.c.moment_trip == 5.
    for previous in PHASES[:PHASES.index(phase)]:
        c.step(previous, .005, PLAN, JOINTS, ZERO, 0.)
    for tx in (1.177, 4.999):
        o = c.step(phase, .005, PLAN, JOINTS, (0., 0., 0., tx, 0., 0.), 0.)
        assert not o.limited and o.moment == pytest.approx(tx)
    with pytest.raises(Trip, match='tip moment'):
        c.step(phase, .005, PLAN, JOINTS, (0., 0., 0., 5., 0., 0.), 0.)


@pytest.mark.parametrize('phase', ['contact_settle', 'contact_scan'])
def test_sustained_moment_still_trips(phase):
    c = seated(moment_warn=.55)
    w = (0., 0., -25., 1.177, 0., 0.)
    for _ in range(49):
        assert c.step(phase, .005, PLAN, (.039, 0., 0.), w, 25.).limited
    with pytest.raises(Trip, match='sustained limit'):
        c.step(phase, .005, PLAN, (.039, 0., 0.), w, 25.)


@pytest.mark.parametrize('phase', ['contact_settle', 'contact_scan'])
def test_recorded_moment_allows_loading(phase):
    c = seated()
    for _ in range(70):
        out = c.step(phase, .005, PLAN, (.039, 0., 0.), (0., 0., -24., 1.5114, 0., 0.), 25.)
        assert not out.limited and out.speed > 0.


@pytest.mark.parametrize('phase', ['contact_settle', 'contact_scan'])
@pytest.mark.parametrize('side', [9., 12.93, 29.999])
def test_lateral_warning_limits_motion_without_timing_out(phase, side):
    c = seated()
    j = (.039, 0., 0.)
    w = force(24., j, side)
    for _ in range(100):
        out = c.step(phase, .005, PLAN, j, w, 25.)
        assert out.limited and not out.centering and not out.settled
        assert out.speed <= 0. and out.side == pytest.approx(side)
    assert c.overload == 0.
    with pytest.raises(Trip, match='lateral force'):
        c.step(phase, .005, PLAN, j, force(24., j, 30.), 25.)


@pytest.mark.parametrize('rx, side', [(.105, 0.), (-.06, 9.), (-.12, 12.)])
def test_rx_tracks_through_rx_and_lateral_warnings_only_in_scan(rx, side):
    c = seated()
    j = (.039, rx, .04)
    w = force(14., j, side)
    for _ in range(50):
        out = c.step('contact_settle', .005, PLAN, j, w, 15.)
        assert out.correction == (0., 0.) and not out.settled
    for _ in range(100):
        out = c.step('contact_scan', .005, PLAN, j, w, 15.)
        assert out.limited and not out.centering and out.speed <= 0.
        assert out.correction[1] == 0.
    assert out.correction[0] == pytest.approx(c.c.rx_track_speed * .5 * (-1 if rx > 0 else 1))


@pytest.mark.parametrize('slide, ry, axial', [
    (.039, .105, 15.), (.039, -.105, 15.), (.033, 0., 15.),
    (.0495, 0., 15.), (.039, 0., 11.), (.039, 0., 19.),
])
def test_rx_and_lateral_warnings_do_not_override_other_holds(slide, ry, axial):
    c = seated()
    j = (slide, .12, ry)
    out = c.step('contact_scan', .005, PLAN, j, force(axial, j, 12.), 15.)
    assert out.limited and out.correction == (0., 0.)


def test_moment_blocks_both_axes_and_push_without_clearing_offsets():
    c = seated(moment_warn=.55)
    j = (.039, .06, -.05)
    for _ in range(100):
        o = c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)
    before = o.correction
    w = list(force(23., j))
    w[3] += .7
    o = c.step('contact_scan', .005, PLAN, j, w, 25.)
    assert o.limited and not o.centering and o.speed <= 0. and o.correction == before
    with pytest.raises(Trip, match='sustained'):
        for _ in range(60):
            c.step('contact_scan', .005, PLAN, j, w, 25.)


@pytest.mark.parametrize('axis', [1, 2])
@pytest.mark.parametrize('sign', [-1, 1])
def test_passive_angle_trip_each_axis(axis, sign):
    c = seated()
    assert c.c.angle_warn == .105
    j = [.039, 0., 0.]
    j[axis] = sign * radians(14.999)
    assert c.step('contact_scan', .005, PLAN, j, force(25., j), 25.).limited
    j[axis] = sign * radians(15.)
    with pytest.raises(Trip, match='passive angle'):
        c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)


@pytest.mark.parametrize('sign', [-1, 1])
def test_lateral_force_trip_is_vector_norm(sign):
    c = seated()
    assert c.c.side_warn == 9.
    j = (.039, 0., 0.)
    assert c.step('contact_scan', .005, PLAN, j, force(25., j, sign * 29.999), 25.).limited
    with pytest.raises(Trip, match='lateral force'):
        c.step('contact_scan', .005, PLAN, j, (sign * 18., 24., -25., 0., 0., 0.), 25.)


@pytest.mark.parametrize('phase', ['contact_settle', 'contact_scan'])
@pytest.mark.parametrize('axis', [1, 2])
@pytest.mark.parametrize('angle', [-8.2617, 14.999])
@pytest.mark.parametrize('side', [0., 20.20])
def test_angle_warning_does_not_time_out(phase, axis, angle, side):
    c = seated()
    j = [.039, 0., 0.]
    j[axis] = radians(angle)
    w = force(24., j, side)
    for _ in range(100):
        out = c.step(phase, .005, PLAN, j, w, 25.)
        assert out.angles[axis-1] == j[axis] and out.limited
        assert not out.centering and not out.settled and out.speed <= 0.
    assert c.overload == 0.
    j[axis] = radians(-15. if angle < 0. else 15.)
    with pytest.raises(Trip, match='passive angle'):
        c.step(phase, .005, PLAN, j, force(24., j, side), 25.)


@pytest.mark.parametrize('angle', [0., .105, -.1442])
@pytest.mark.parametrize('side', [0., 12.93])
def test_travel_still_trips_at_250_ms(angle, side):
    c = seated()
    # An angle or lateral warning must not bridge two travel excursions.
    for slide, count in [(.033, 35), (.039, 1), (.033, 49)]:
        j = (slide, angle, 0.)
        w = force(25., j, side)
        for _ in range(count):
            c.step('contact_scan', .005, PLAN, j, w, 25.)
    assert c.overload == pytest.approx(.245)
    with pytest.raises(Trip, match='sustained limit'):
        c.step('contact_scan', .005, PLAN, j, w, 25.)


def test_lost_contact_and_retract():
    c = seated()
    with pytest.raises(Trip, match='lost'):
        for _ in range(30):
            c.step('contact_scan', .005, PLAN, JOINTS, ZERO, 25.)
    c = seated()
    o = c.step('contact_scan', .005, PLAN, (.039, 0., 0.), force(25.), 25.)
    r = c.step('retract', .005, PLAN, JOINTS, ZERO, 0.)
    assert r.tool == o.tool and r.speed == 0.


@pytest.mark.parametrize('j,f,dt', [
    ((.0299, 0., 0.), 25., .005), ((.05, radians(16.), 0.), 25., .005),
    ((.05, 0., -radians(16.)), 25., .005), (JOINTS, 50., .005), (JOINTS, nan, .005),
    (JOINTS, 25., .1), ((nan, 0., 0.), 10., .005),
])
def test_fault_is_terminal(j, f, dt):
    c = seated()
    with pytest.raises(Trip):
        c.step('contact_scan', dt, PLAN, j, force(f), 25.)
    with pytest.raises(Trip, match='latched'):
        c.step('contact_scan', .005, PLAN, JOINTS, force(25.), 25.)


@pytest.mark.parametrize('kw', [dict(free_slide=.03), dict(stroke_trip=.04), dict(rx_track_limit=.28),
                                dict(moment_warn=5.01), dict(mass=0.), dict(side_warn=30.), dict(angle_tau=nan)])
def test_validation(kw):
    with pytest.raises(Trip):
        replace(Settings(), **kw)


def test_timestamp_skew_and_receipt(monkeypatch):
    monkeypatch.setattr('time.monotonic', lambda: 4.)
    f = Feedback(Settings())
    h = SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0))
    for key in (1, 2, 3, 'tcp', 'force'):
        f.put(key, h, key)
    assert f.read(10.01, 4.01) == ((1, 2, 3), 'tcp')
    with pytest.raises(Trip):
        f.put(1, h, 2.)
    with pytest.raises(Trip):
        f.read(10.01, 4.2)
    h.stamp.nanosec = 30_000_000
    f.put(1, h, 2.)
    assert f.cfg.max_skew == f.cfg.max_gap == .05
    assert f.read(10.04, 4.04) == ((2., 2, 3), 'tcp')
    with pytest.raises(Trip, match='stale/future feedback'):
        f.read(10.051, 4.04)
    f.cfg = replace(f.cfg, max_skew=.025)
    with pytest.raises(Trip, match='skew'):
        f.read(10.04, 4.04)


def guard():
    c, r = Mock(), Mock()
    r.getActualTCPPose.return_value = [0.]*6
    g = ServoGuard(c, r, .03, 200.)
    g.state('approach')
    m = PoseStamped()
    m.pose.orientation.w = 1.
    m.header.frame_id = 'base'
    m.header.stamp.sec = 10
    return g, m


@pytest.mark.parametrize('fault', ['age', 'mono', 'fault', 'finished', 'duplicate',
                                   'disconnect', 'tracking', 'jump', 'reject'])
def test_servo_watchdog_no_resurrection(fault):
    g, m = guard()
    g.accept(m, 10., 20.)
    g.tick(10., 20.)
    assert g.c.servoL.call_count == 1
    if fault in ('fault', 'finished'):
        g.state(fault)
    if fault == 'jump':
        m.pose.position.x = .1
        m.header.stamp.nanosec = 5_000_000
    if fault in ('jump', 'duplicate'):
        g.accept(m, 10.005, 20.005)
    if fault == 'reject':
        g.c.servoL.return_value = False
    if fault == 'tracking':
        g.r.getActualTCPPose.return_value = [.01, 0., 0., 0., 0., 0.]
    if fault == 'disconnect':
        g.r.isConnected.return_value = False
    g.tick(10.1 if fault == 'age' else 10.01, 20.1 if fault == 'mono' else 20.01)
    assert g.terminal
    g.accept(m, 10., 20.)
    g.tick(10., 20.)
    g.c.servoStop.assert_called_once()
    assert g.c.servoL.call_count == (2 if fault == 'reject' else 1)


@pytest.mark.parametrize('fault', ['stale', 'future', 'frame', 'q', 'not_ready', 'first'])
def test_reject_first(fault):
    g, m = guard()
    if fault == 'q':
        m.pose.orientation.w = 0.
    if fault == 'frame':
        m.header.frame_id = 'tool0'
    if fault == 'not_ready':
        g.enabled = False
    if fault == 'first':
        m.pose.position.x = .003
    g.accept(m, {'stale': 11., 'future': 9.}.get(fault, 10.), 20.)
    g.tick(10., 20.)
    assert g.terminal
    g.c.servoL.assert_not_called()


def test_ry_dead_zone_and_correction_bound():
    c = seated()
    j = [.039, 0., 0.]
    j[2] = .005
    for _ in range(100):
        o = c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)
    assert o.correction == (0., 0.)
    j[2] = .09
    for _ in range(2300):
        o = c.step('contact_scan', .005, PLAN, j, force(25., j), 25.)
    assert o.correction[1] == c.c.center_limit


def test_servo_state_out_of_order_and_unexpected_restart():
    g, msg = guard()
    g.accept(msg, 10., 20.)
    g.tick(10., 20.)
    g.state('contact_scan')
    g.state('approach')
    g.tick(10.005, 20.005)
    assert g.terminal and g.status.startswith('fault')
    g.c.servoStop.assert_called_once()
    g.c.servoL.assert_called_once()


def initial_contact():
    c = CooperativeControl(Settings())
    for phase in ('approach', 'pre_contact'):
        c.step(phase, .005, PLAN, JOINTS, ZERO, 0.)
    c.step('contact_settle', .005, PLAN, JOINTS, force(5.), 5.)
    return c


def test_initial_dip_holds_command_and_can_recover():
    c = initial_contact()
    previous = c.last
    j = (.0498, .005, -.007)
    for _ in range(63):
        out = c.step('contact_settle', .005, PLAN, j, force(2., j), 5.)
        assert out.tool == previous and out.speed == 0. and not out.settled
    c.step('contact_settle', .005, PLAN, JOINTS, force(5.), 5.)
    assert c.lost == 0. and not c.failed


def test_initial_loss_times_out_and_latches():
    c = initial_contact()
    for _ in range(99):
        c.step('contact_settle', .005, PLAN, JOINTS, ZERO, 5.)
    with pytest.raises(Trip, match='contact lost'):
        c.step('contact_settle', .005, PLAN, JOINTS, ZERO, 5.)
    with pytest.raises(Trip, match='latched'):
        c.step('contact_settle', .005, PLAN, JOINTS, force(5.), 5.)


@pytest.mark.parametrize('phase', ['contact_settle', 'contact_scan'])
def test_no_extended_hold_after_compression(phase):
    c = seated()
    for _ in range(19):
        c.step(phase, .005, PLAN, JOINTS, ZERO, 25.)
    with pytest.raises(Trip, match='contact lost'):
        c.step(phase, .005, PLAN, JOINTS, ZERO, 25.)


def test_hold_still_checks_instantaneous_load():
    c = initial_contact()
    for _ in range(25):
        c.step('contact_settle', .005, PLAN, JOINTS, ZERO, 5.)
    with pytest.raises(Trip, match='tip moment'):
        c.step('contact_settle', .005, PLAN, JOINTS, (0., 0., 0., 5., 0., 0.), 5.)


def entry_step(f, q=0., side=0.):
    c = initial_contact()
    c.force = 5.
    c.v = c.u = 0.
    j = (.05-q, 0., 0.)
    return c.step('contact_settle', .005, PLAN, j, force(f, j, side), 5.)


@pytest.mark.parametrize('q', [0., .0001, .00055, .00099, .0011])
def test_entry_small_error_is_symmetric(q):
    push, unload = entry_step(4., q), entry_step(6., q)
    assert push.speed > 0.
    assert unload.speed == pytest.approx(-push.speed)
    assert not push.centering and not unload.centering


def test_entry_compression_blend_and_overload_release():
    speeds = [entry_step(4., q).speed for q in (0., .0001, .00055, .001, .0011)]
    assert speeds[0] == pytest.approx(.05*speeds[-1])
    assert speeds[0] == speeds[1] < speeds[2] < speeds[3]
    assert speeds[3] == pytest.approx(speeds[-1])
    for excess, gain in [(2., .05), (3., .525), (4., 1.), (8., 1.)]:
        full = entry_step(5.+excess, .0011)
        assert full.speed < 0.
        assert entry_step(5.+excess).speed == pytest.approx(full.speed*gain)
    assert entry_step(6., side=9.).speed == pytest.approx(entry_step(6., .0011).speed)
    assert entry_step(4., side=9.).speed == 0.


def test_unloading_stays_full_if_slide_reopens():
    c = seated()
    c.force, c.u, c.v = 5., 0., 0.
    o = c.step('contact_settle', .005, PLAN, JOINTS, force(6.), 5.)
    assert c.seated_once and o.speed == pytest.approx(entry_step(6., .0011).speed)


def test_entry_recorded_overshoot_and_zero_offset():
    # 19:29 initial pressure rise, one encoder count beyond the free reference.
    c = initial_contact()
    j = (.0500152587890625, 0., 0.)
    c.force, c.u, c.v = 5., 0., 0.
    for i, f in enumerate((5.31, 5.80, 6.25, 6.60, 6.72, 6.29, 5.23, 4.32)):
        for k in range(20):
            target = 5.02+.0025*(20*i+k)
            o = c.step('contact_settle', .005, PLAN, j, force(f, j), target)
            assert o.reference == 0. and o.offset > -.000006
            assert not o.settled and not c.seated_once
    assert o.speed > 0.
    held = c.step('contact_settle', .005, PLAN, j, force(2.94, j), target)
    assert held.tool == o.tool and held.speed == 0.


def test_small_compression_scan_keeps_short_loss_timer_and_centering_gate():
    c = initial_contact()
    j = (.0498, .05, 0.)
    for _ in range(150):
        out = c.step('contact_settle', .005, PLAN, j, force(15., j), 15.)
    assert out.settled and not c.seated_once
    out = c.step('contact_scan', .005, PLAN, j, force(15., j), 15.)
    assert not out.centering and not c.seated_once
    for _ in range(19):
        c.step('contact_scan', .005, PLAN, j, ZERO, 15.)
    with pytest.raises(Trip, match='contact lost'):
        c.step('contact_scan', .005, PLAN, j, ZERO, 15.)
