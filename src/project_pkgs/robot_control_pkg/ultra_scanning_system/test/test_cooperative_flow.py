"""Exercise the actual callbacks without starting ROS, a launch process or a driver."""
from importlib.util import module_from_spec, spec_from_file_location
import os
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, WrenchStamped
from launch import LaunchContext
from launch.actions import TimerAction
from launch_ros.actions import Node as LaunchNode
import pytest
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from ultra_scanning_system.asm_ee_command_math import compose_transform, invert_transform
from ultra_scanning_system.cooperative_control import tool_tip, distance
from ultra_scanning_system.cooperative_scan import CooperativeScan, Phase
from ur5_rtde_control.cooperative_servo import ServoGuard, target_from_pose


def launch_module():
    path = Path(get_package_share_directory('ultra_scanning_system'))
    spec = spec_from_file_location('motion', path/'launch/ultra_scanning_motion.launch.py')
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('v,mode', [('4', 'legacy'), ('5', 'legacy'), ('5', 'cooperative')])
def test_exclusive_launch(v, mode):
    launch = launch_module()
    ctx = LaunchContext()
    ctx.launch_configurations.update(asm_version=v, asm_control=mode)
    found = []
    for action in launch.generate_launch_description().entities:
        if isinstance(action, TimerAction):
            for n in action.actions:
                if isinstance(n, LaunchNode) and (n.condition is None or n.condition.evaluate(ctx)):
                    name = n.node_executable
                    found.append(name if isinstance(name, str) else name.perform(ctx))
    always = {'dynamic_gravity_compensation_node', 'frequency_tool_do_trigger_node'}
    original = {'admittance_controller_node', 'rtde_servol_frame_pose_controller_node',
                'scan_pose_mux', 'contact_scan_trajectory_node'}
    pair = {'cooperative_servo', 'cooperative_scan'}
    assert set(found) == always | (pair if mode == 'cooperative' else original)
    assert len(found) == len(set(found))


def test_no_v4_cooperative():
    ctx = LaunchContext()
    ctx.launch_configurations.update(asm_version='4', asm_control='cooperative')
    with pytest.raises(RuntimeError):
        launch_module()._resolve_path(ctx)


class Endpoint:
    def __init__(self):
        self.n = 0
        self.value = None

    def publish(self, value):
        self.n += 1
        self.value = value

    def get_subscription_count(self):
        return 1


class VirtualHardware:
    sent = 0
    stops = 0

    def isConnected(self):
        return True

    def getActualTCPPose(self):
        return self.actual

    def servoL(self, *args):
        self.sent += 1
        return True

    def servoStop(self):
        self.stops += 1
        return True


def run_flow(monkeypatch, tmp_path, inject=None, *, target=25.):
    fixture = tmp_path/'short.txt'
    fixture.write_text('0 0 0 0 0 0\n0.002 0 0 0.001 0 0\n')
    path = os.environ.get('V5_OFFLINE_TEST_PATH', str(fixture)) if not inject else str(fixture)
    params = dict(path_file=path, publish_rate=200., force_axis_sign=-1.,
                  contact_force_threshold=5., max_contact_force=50.,
                  target_contact_force=target, force_ramp_rate=.5, pre_contact_speed=.0001,
                  approach_linear_speed=.02, max_linear_speed=.02, retract_distance=.05,
                  wait_for_first_wrench=True)
    if inject in ('wait', 'skew'):
        # A tighter skew limit is needed to exercise skew separately from message age.
        params['coop.max_skew'] = .025
    if inject == 'lever':
        # Exercise the original lever-arm fault with the previous configured threshold.
        params.update({'coop.moment_warn': .55, 'coop.moment_trip': 1.1})
    now = 100.
    def mono():
        return now

    def stamp():
        return Time(nanoseconds=round(now*1e9))

    logger = SimpleNamespace(info=lambda msg, **kw: print(msg), warn=print, error=print)
    monkeypatch.setattr(Node, '__init__', lambda *a, **kw: None)
    monkeypatch.setattr(Node, 'declare_parameter', lambda _, k, v: SimpleNamespace(
        value=params.setdefault(k, v)))
    monkeypatch.setattr(Node, 'get_parameter', lambda _, k: SimpleNamespace(value=params[k]))
    monkeypatch.setattr(Node, 'get_logger', lambda _: logger)
    subscriptions = {}

    def subscribe(_, msg_type, topic, callback, qos_profile):
        subscriptions[topic] = qos_profile

    monkeypatch.setattr(Node, 'create_subscription', subscribe)
    monkeypatch.setattr(Node, 'create_timer', lambda *a, **kw: None)
    monkeypatch.setattr(Node, 'create_publisher', lambda *a, **kw: Endpoint())
    monkeypatch.setattr(Node, 'get_clock', lambda _: SimpleNamespace(now=stamp))
    monkeypatch.setattr('time.monotonic', mono)
    n = CooperativeScan()
    if inject == 'qos':
        return subscriptions
    hw = VirtualHardware()
    guard = ServoGuard(hw, hw, .03, 200.)
    p0 = n.path_points[0]
    home = compose_transform((p0.position, p0.orientation_xyzw), ((0., 0., -.001), (0., 0., 0., 1.)))
    tcp = compose_transform(home, invert_transform(tool_tip(.05, 0., 0.)))
    history = []
    start = None
    max_step = [0., 0.]
    last_pub = 0
    for i in range(1000000):
        now = 100.+i*.005
        if not history or history[-1] != n.state:
            history.append(n.state)
            guard.state(n.state.value)
            print(i*.005, n.state.value)
        if n.state in (Phase.FAULT, Phase.FINISHED):
            break
        if n.state == Phase.RETRACT and start is None:
            start = tcp
        if n.state == Phase.CONTACT_SCAN:
            assert n.contact_force_ref == target and n.control_wrench_ref[2] == -target
        via = n.state in (Phase.CONTACT_SETTLE, Phase.CONTACT_SCAN)
        f = n.contact_force_ref if via else (5. if n.state == Phase.PRE_CONTACT else 0.)
        q = max(0., (f-9.)/1400.)
        arm = PoseStamped()
        arm.header.stamp = stamp().to_msg()
        arm.header.frame_id = 'base'
        pos, r = arm.pose.position, arm.pose.orientation
        pos.x, pos.y, pos.z = tcp[0]
        r.x, r.y, r.z, r.w = tcp[1]
        n._tcp(arm)
        hw.actual = target_from_pose(arm.pose)
        for j, x in enumerate((.05-q, 0., 0.), 1):
            if inject == 'wait' and j == 3 and (i < 240 or 260 <= i < 280):
                continue
            if inject in ('stale', 'skew') and via and j == 3:
                continue
            msg = JointState(name=[f'brt_encoder{j}_joint'], position=[x])
            msg.header.stamp = stamp().to_msg()
            n._joint(j, msg)
        w = WrenchStamped()
        w.header.stamp = stamp().to_msg()
        w.header.frame_id = 'asm_force_sensor_link'
        w.wrench.force.z = -51. if inject == 'force' and via else -f
        if inject == 'moment' and n.started is not None:
            w.wrench.torque.x = 5.2
        if inject == 'lever' and n.started is not None:
            w.wrench.force.x = 5.
        n._on_wrench(w)
        if inject != 'wait' or i >= 230:
            n._status(String(data=guard.status))
        if inject == 'wait':
            n.cmd.get_subscription_count = lambda: int(i != 230)
        n._on_timer()
        if inject == 'wait':
            if n.started is not None:
                assert i == 330 and n.state == Phase.APPROACH
                return
            assert n.cmd.n == 0 and i < 330
        if n.cmd.n != last_pub:
            guard.accept(n.cmd.value, now+1.e-6, now)
            guard.tick(now+1.e-6, now)
            assert not guard.terminal, guard.status
            last_pub = n.cmd.n
            delta = distance(tcp, n.out.tool)
            max_step = [max(a, b) for a, b in zip(max_step, delta)]
            tcp = n.out.tool
    print('samples', hw.sent, 'max step (m,rad)', max_step)
    assert guard.terminal and hw.stops == 1 and hw.sent > 0
    if inject:
        assert n.state == Phase.FAULT
        n._on_timer()
        assert n.cmd.n == last_pub
    else:
        assert history == [Phase.APPROACH, Phase.PRE_CONTACT, Phase.CONTACT_SETTLE,
                           Phase.CONTACT_SCAN, Phase.RETRACT, Phase.FINISHED]
        assert distance(tcp, start)[0] == pytest.approx(.05, abs=1.e-6)
        assert max_step[0] <= .000401 and max_step[1] <= .000501


@pytest.mark.parametrize('inject', [None, 'force', 'stale'])
def test_flow(monkeypatch, tmp_path, inject):
    run_flow(monkeypatch, tmp_path, inject)


def test_flow_15n(monkeypatch, tmp_path):
    run_flow(monkeypatch, tmp_path, target=15.)


def test_feedback_latest_sample_only(monkeypatch, tmp_path):
    subscriptions = run_flow(monkeypatch, tmp_path, 'qos')
    for i in (1, 2, 3):
        qos = subscriptions[f'/encoder{i}/joint_state']
        assert qos.history == HistoryPolicy.KEEP_LAST and qos.depth == 1
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
        assert qos.durability == DurabilityPolicy.VOLATILE
    assert subscriptions['/external_force_torque_wrench_compensated'] == 1
    assert subscriptions['/tcp_pose_broadcaster/pose'] == 1
    assert subscriptions['/scan/cooperative/servo_status'] == 1


def test_wait_reasons_and_recovery(monkeypatch, tmp_path, capsys):
    run_flow(monkeypatch, tmp_path, 'wait')
    log = capsys.readouterr().out
    assert 'encoder_qos=BEST_EFFORT depth=1' in log
    assert log.count('reason=no servo heartbeat') == 2
    assert 'reason=no tool0 subscriber' in log
    assert 'reason=missing feedback' in log and 'Ry=missing' in log
    assert 'reason=feedback skew' in log and 'reason=stale/future feedback' in log
    assert 'age_ms(header/receipt)' in log and 'window_ms=' in log
    assert 'P unloaded reference 0.050000 m samples=51 resets=1' in log


@pytest.mark.parametrize('source', ['moment', 'lever'])
def test_moment_diagnostics(monkeypatch, tmp_path, capsys, source):
    run_flow(monkeypatch, tmp_path, source)
    log = capsys.readouterr().out
    assert log.index('V5 cooperative fault: tip moment') < log.index('V5 trip frame')
    assert log.count('V5 trip frame phase=approach') == 1
    assert log.count('V5 pre-trip force_ns=') == 5
    warn, trip = ('5', '5') if source == 'moment' else ('0.55', '1.1')
    assert f'Mxy warn_Nm={warn} trip_Nm={trip}' in log
    assert f'previous_Mxy_Nm=0.000000 warn_Nm={warn} trip_Nm={trip} ' in log
    assert 'comp_T_Nm=' in log and 'lever_cross_F_Nm=' in log and 'tip_T_Nm=' in log
    if source == 'moment':
        assert ' Mxy_Nm=5.200000 ' in log
    else:
        assert 'comp_F_N=(5.000000,' in log
        assert float(log.split(' Mxy_Nm=')[1].split()[0]) > 1.1


def test_installed_settings_match_offline_model():
    from dataclasses import asdict
    import yaml
    from ultra_scanning_system.cooperative_control import Settings
    path = Path(get_package_share_directory('ultra_scanning_system'))
    data = yaml.safe_load((path/'config/cooperative_v5.yaml').read_text())
    assert data['contact_scan_trajectory_node']['ros__parameters']['coop'] == asdict(Settings())


@pytest.mark.parametrize('delta', [-.003, 0., .0024])
def test_segment_offsets_match_batch(delta):
    from robot_trajectory_planner.path_map_trajectory_logic import PathMapTrajectory, PoseState
    from ultra_scanning_system.contact_scan_trajectory_logic import (
        align_contact_path_start, apply_contact_offset, compute_approach_axis,
    )
    points = (
        PoseState((.1, .2, .3), (0., 0., 0., 1.)),
        PoseState((.16, .22, .35), (0., .6, 0., .8)),
        PoseState((.22, .26, .4), (.6, 0., 0., .8)),
    )
    start = PoseState((.103, .201, .302), (.5, .5, .5, .5))
    axes = tuple(compute_approach_axis(p.orientation_xyzw, approach_axis_sign=1.)
                 for p in points)
    n = SimpleNamespace(path_points=points, _path_axes=axes, delta_c=delta,
                        max_linear_speed=.2, max_angular_speed=1.)
    CooperativeScan._prepare_contact_path(n)
    CooperativeScan._start_contact_scan(n, start)
    batch = apply_contact_offset([(p.position, p.orientation_xyzw) for p in points],
                                 delta_c=delta, approach_axis_sign=1.)
    aligned = align_contact_path_start(batch, stable_pose=(start.position, start.orientation_xyzw))
    reference = PathMapTrajectory(waypoints=[PoseState(*p) for p in aligned], start_pose=start,
                                  max_linear_speed=.2, max_angular_speed=1., loop_path=False)
    for i in range(2000):
        dt = (.005, .021, .003)[i % 3]
        assert n.trajectory.advance(dt) == reference.advance(dt)
        if reference.finished:
            break
    assert n.trajectory.finished and reference.finished


def test_skew_fault_reports_feedback_timing(monkeypatch, tmp_path, capsys):
    run_flow(monkeypatch, tmp_path, 'skew')
    log = capsys.readouterr().out
    assert 'V5 cooperative fault: feedback skew' in log
    assert 'V5 feedback fault phase=contact_settle age_ms(header/receipt)' in log


def test_force_ramp_pauses_for_initial_low_force():
    node = SimpleNamespace(
        controller=SimpleNamespace(seated_once=False), state=Phase.CONTACT_SETTLE,
        latest_wrench=(0., 0., -2.49, 0., 0., 0.), contact_force_ref=5.,
        target_contact_force=25., force_ramp_rate=.5, force_axis='z',
        force_axis_sign=-1., zero_torque_rx_ry_enabled=False, torque_ramp_rate=.1,
        control_wrench_ref=(0., 0., -5., 0., 0., 0.), control_wrench_ramp_frame='sensor',
        _publish_control_wrench_vector=lambda *args, **kwargs: None)
    n = object.__new__(CooperativeScan)
    n.__dict__.update(vars(node))
    for _ in range(63):
        n._publish_target_control_wrench(.005)
        assert n.contact_force_ref == 5. and n.control_wrench_ref[2] == -5.
    n.latest_wrench = (0., 0., -5., 0., 0., 0.)
    n._publish_target_control_wrench(.005)
    assert n.contact_force_ref == pytest.approx(5.0025)


def settle_fixture(measured, compression, target=15.):
    from ultra_scanning_system.cooperative_control import CooperativeControl, Settings
    from robot_trajectory_planner.path_map_trajectory_logic import PoseState

    pose = PoseState((.1, .2, .3), (0., 0., 0., 1.))
    plan = pose.position, pose.orientation_xyzw
    controller = CooperativeControl(Settings())
    for phase in ('approach', 'pre_contact'):
        controller.step(phase, .005, plan, (.05, 0., 0.), (0.,)*6, 0.)
    w = (0., 0., -measured, 0., 0., 0.)
    for _ in range(50):
        out = controller.step('contact_settle', .005, plan, (.05-compression, 0., 0.), w, target)
    n = object.__new__(CooperativeScan)
    n.state = Phase.CONTACT_SETTLE
    n.out = out
    n.current_pose = n.contact_settle_pose = n.last_published_desired_pose = pose
    n.force_axis, n.force_axis_sign, n.latest_wrench = 'z', -1., w
    n.max_contact_force = 50.
    n.target_contact_force = n.contact_force_ref = target
    n.contact_settle_force_tolerance = 8.
    n.contact_settle_duration = .5
    n.contact_settle_stable_time = 0.
    n._publish_target_control_wrench = lambda dt: None
    n._publish_pose_twist_accel = lambda *args: None
    n._start_contact_scan = lambda start: None
    n._set_state = lambda state, **kw: setattr(n, 'state', state)
    return n


@pytest.mark.parametrize('measured,q,target,expected', [
    (14.75, .000214, 15., True), (15., .000107, 15., True),
    (15., .00009, 15., False), (15., 0., 15., False),
    (12., .0015, 15., False), (16.1, .0015, 15., False),
    (21., .0015, 25., False), (24.5, .0015, 25., True),
])
def test_force_settle_dwell(measured, q, target, expected):
    n = settle_fixture(measured, q, target)
    for _ in range(99):
        n._run_cycle(.005)
    assert n.state == Phase.CONTACT_SETTLE
    n._run_cycle(.005)
    assert (n.state == Phase.CONTACT_SCAN) == expected


@pytest.mark.parametrize('cause', ['force_span', 'raw', 'filtered', 'ramp', 'limited', 'tighter'])
def test_force_window_restarts_after_interruption(cause):
    from dataclasses import replace
    n = settle_fixture(14.8, .0002)
    for _ in range(99):
        n._run_cycle(.005)
    assert n.contact_settle_stable_time == pytest.approx(.495)
    original = n.out
    if cause == 'force_span':
        n.out = replace(original, force=15.4)
    elif cause == 'raw':
        n.latest_wrench = (0., 0., -16.2, 0., 0., 0.)
    elif cause == 'filtered':
        n.out = replace(original, force=13.9)
    elif cause == 'ramp':
        n.contact_force_ref = 14.99
    elif cause == 'limited':
        n.out = replace(original, limited=True, settled=False)
    else:
        n.contact_settle_force_tolerance = .1
    n._run_cycle(.005)
    assert n.contact_settle_stable_time == 0. and n.state == Phase.CONTACT_SETTLE
    n.out = replace(original, force=15.5)
    n.latest_wrench = (0., 0., -15.5, 0., 0., 0.)
    n.contact_settle_force_tolerance = 8.
    n.contact_force_ref = 15.
    for _ in range(99):
        n._run_cycle(.005)
    assert n.state == Phase.CONTACT_SETTLE
    n._run_cycle(.005)
    assert n.state == Phase.CONTACT_SCAN
