"""V5-only adapter. Run force, pose and path updates on the same timer."""
from collections import deque
from dataclasses import asdict, replace
from statistics import median
import math
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from robot_trajectory_planner.path_map_trajectory_logic import PathMapTrajectory, PoseState
from .asm_ee_command_math import compose_transform
from .contact_scan_trajectory_logic import ContactScanState as Phase, compute_approach_axis
from .contact_scan_trajectory_node import ContactScanTrajectoryNode
from .cooperative_control import (
    INITIAL_HOLD_SECONDS, MIN_CONTACT_FORCE, P_RESPONSE, CooperativeControl, Settings, Trip, check,
    distance, sensor_tip, tip_moment, tool_tip, valid_pose,
)


# Additional V5 limits on the shared trajectory node's force/dwell check.
SETTLE_ERROR_N = 1.0
SETTLE_SPAN_N = 0.5


# Each encoder message is an absolute position. Prefer a fresh sample over retransmission.
ENCODER_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class Feedback:
    def __init__(self, cfg):
        self.cfg = cfg
        self.samples = {}

    def put(self, key, header, data):
        stamp = header.stamp.sec + header.stamp.nanosec*1.e-9
        old = self.samples.get(key)
        check(stamp > 0. and (old is None or stamp > old[0]), f'{key} stamp')
        self.samples[key] = stamp, time.monotonic(), data

    def timing(self, now, mono):
        """Format only on wait/fault, using the same two clocks as read()."""
        fields = []
        for key, label in ((1, 'P'), (2, 'Rx'), (3, 'Ry'), ('force', 'force'), ('tcp', 'tcp')):
            if key not in self.samples:
                fields.append(f'{label}=missing')
                continue
            stamp, arrival, _ = self.samples[key]
            fields.append(f'{label}={(now-stamp)*1000:.2f}/{(mono-arrival)*1000:.2f}')
        stamps = [x[0] for x in self.samples.values()]
        skew = f'{(max(stamps)-min(stamps))*1000:.2f}' if len(stamps) == 5 else 'n/a'
        return ('age_ms(header/receipt) ' + ' '.join(fields)
                + f' max_age_ms={self.cfg.max_gap*1000:g}'
                + f' skew_ms={skew} max_skew_ms={self.cfg.max_skew*1000:g}')

    def read(self, now, mono):
        check(len(self.samples) == 5, 'missing feedback')
        stamps, arrivals, _ = zip(*self.samples.values())
        check(0 <= now-max(stamps) and now-min(stamps) <= self.cfg.max_gap,
              'stale/future feedback')
        check(0 <= mono-min(arrivals) <= self.cfg.max_gap, 'feedback receipt timeout')
        check(max(stamps)-min(stamps) <= self.cfg.max_skew, 'feedback skew')
        return (tuple(self.samples[i][2] for i in (1, 2, 3)), self.samples['tcp'][2])


class CooperativeScan(ContactScanTrajectoryNode):
    def __init__(self):
        # Use the latest compensated sample, just as for the stamped TCP feedback.
        super().__init__(wrench_depth=1)
        self.cfg = Settings(**{
            k: self.declare_parameter('coop.'+k, v).value
            for k, v in asdict(Settings()).items()})
        check(self.force_axis == 'z' and self.force_axis_sign == -1.
              and self.approach_axis_sign == 1. and self.contact_force_threshold == 5.
              and 5. < self.target_contact_force < self.max_contact_force <= self.cfg.force_trip
              and 0. < self.force_ramp_rate and self.retract_distance > self.cfg.z_limit
              and self.contact_settle_duration >= .5 and self.publish_rate >= 100.,
              'inconsistent V5 contact parameters')
        # The legacy 0.5 m search bound is unrelated to the P stroke.
        self.max_search_distance = min(.005, self.max_search_distance)
        check(0. < self.max_search_distance and 0. < self.pre_contact_speed <= .0001,
              'contact search settings')
        # Complete all O(N) preparation before the timer starts issuing commands.
        self.path_points = tuple(self.path_points)
        self._path_axes = tuple(
            compute_approach_axis(p.orientation_xyzw, approach_axis_sign=self.approach_axis_sign)
            for p in self.path_points)
        self._settle_min = self._settle_max = 0.
        self.free_samples = []
        self._wait_logged = {}
        self._window_resets = 0
        self._servo_status = 'missing'
        self._wrench_history = deque(maxlen=6)
        self.controller = None
        self.feedback = Feedback(self.cfg)
        self.out = None
        self.ready_at = self.status_at = self.started = None
        self.retract_wait = 0.
        self.cmd = self.create_publisher(PoseStamped, '/scan/cooperative/tool0', 1)
        self.diag = self.create_publisher(Float64MultiArray, '/scan/cooperative/diagnostics', 1)
        self.create_subscription(PoseStamped, '/tcp_pose_broadcaster/pose', self._tcp, 1)
        for i in (1, 2, 3):
            self.create_subscription(JointState, f'/encoder{i}/joint_state',
                                     lambda msg, i=i: self._joint(i, msg), ENCODER_QOS)
        self.create_subscription(
            String, '/scan/cooperative/servo_status', self._status, 1)
        self.get_logger().warn(
            'Experimental V5 cooperative scan. Waiting for unloaded feedback. '
            f'encoder_qos={ENCODER_QOS.reliability.name} depth={ENCODER_QOS.depth} '
            f'Mxy warn_Nm={self.cfg.moment_warn:g} trip_Nm={self.cfg.moment_trip:g} '
            f'initial_z_gain_bidir={self.cfg.entry_factor:g} '
            f'initial_hold_ms={INITIAL_HOLD_SECONDS*1000:g} '
            f'settle_tolerance_N={self.contact_settle_force_tolerance:g} '
            f'V5_force_window_N={SETTLE_ERROR_N:g} span_N={SETTLE_SPAN_N:g} '
            f'dwell_s={self.contact_settle_duration:g} P_response_mm={1000*P_RESPONSE:g}')

    def _fault(self, reason):
        if self.state not in (Phase.FAULT, Phase.FINISHED):
            self._set_state(Phase.FAULT, reason=reason)
            self.get_logger().error('V5 cooperative fault: '+reason)
            self._publish_zero_control_wrench()

    def _log_wait(self, reason, now, subscribers):
        if self.ready_at is not None:
            self._window_resets += 1
        # Log the first occurrence of each cause, then at most once per second per cause.
        last = self._wait_logged.get(reason)
        if last is not None and now-last < 1.:
            return
        self._wait_logged[reason] = now
        age = 'n/a' if self.status_at is None else f'{(now-self.status_at)*1000:.1f}'
        window = 0. if self.ready_at is None else (now-self.ready_at)*1000
        timing = self.feedback.timing(self.stamp.nanoseconds*1.e-9, now)
        self.get_logger().warn(
            f'V5 startup wait reason={reason} servo={self._servo_status} '
            f'heartbeat_ms={age} max_heartbeat_ms=200 tool0_subscribers={subscribers} '
            f'window_ms={window:.1f}/250 resets={self._window_resets} {timing}')

    def _log_trip_frame(self, phase, now):
        # Called after fault publication. The rejected frame never reaches self.out.
        def vec(values):
            return '(' + ','.join(f'{x:.6f}' for x in values) + ')'

        s, rx, ry = self.joints
        w = self.latest_wrench
        x, y, z = sensor_tip(*self.joints)[0]
        fx, fy, fz = w[:3]
        cross = (y*fz-z*fy, z*fx-x*fz, x*fy-y*fx)
        tip = tip_moment(self.joints, w)
        previous = 'n/a' if self.out is None else f'{self.out.moment:.6f}'
        timing = self.feedback.timing(self.stamp.nanoseconds*1.e-9, now)
        self.get_logger().error(
            f'V5 trip frame phase={phase} elapsed_ms={(now-self.started)*1000:.2f} '
            f'cycle_ns={self.stamp.nanoseconds} force_ns={self._wrench_history[-1][0]} '
            f'low_force_ms={self.controller.lost*1000:.1f} seated_once={self.controller.seated_once} '
            f'Mxy_Nm={math.hypot(*tip[:2]):.6f} previous_Mxy_Nm={previous} '
            f'warn_Nm={self.cfg.moment_warn:g} trip_Nm={self.cfg.moment_trip:g} '
            f'comp_F_N={vec(w[:3])} comp_T_Nm={vec(w[3:])} '
            f'lever_m={vec((x, y, z))} lever_cross_F_Nm={vec(cross)} tip_T_Nm={vec(tip)} '
            f'slide_mm={s*1000:.4f} compression_mm={(self.cfg.free_slide-s)*1000:.4f} '
            f'Rx_deg={math.degrees(rx):.4f} Ry_deg={math.degrees(ry):.4f} {timing}')
        for stamp, sample in list(self._wrench_history)[:-1]:
            self.get_logger().error(
                f'V5 pre-trip force_ns={stamp} comp_F_N={vec(sample[:3])} '
                f'comp_T_Nm={vec(sample[3:])}')

    def _status(self, msg):
        if msg.data not in ('ready', 'running'):
            self._fault(msg.data)
        else:
            self.status_at = time.monotonic()
            self._servo_status = msg.data

    def _on_current_pose(self, msg):
        # Parent Pose has no acquisition stamp. Use stamped tool0 and 3 encoders below.
        pass

    def _on_wrench(self, msg):
        try:
            check(msg.header.frame_id == 'asm_force_sensor_link', 'wrench frame')
            super()._on_wrench(msg)
            w = self.latest_wrench
            check(all(map(math.isfinite, w)) and -5. < -w[2] < self.max_contact_force
                  and math.hypot(*w[:2]) < self.cfg.side_trip, 'invalid or excessive load')
            self.feedback.put('force', msg.header, w)
            stamp = msg.header.stamp
            self._wrench_history.append((stamp.sec*10**9+stamp.nanosec, w))
        except Trip as exc:
            self._fault(str(exc))

    def _joint(self, i, msg):
        try:
            check(list(msg.name) == [f'brt_encoder{i}_joint'] and len(msg.position) == 1
                  and math.isfinite(msg.position[0]), 'encoder identity or value')
            val = msg.position[0]
            if i == 1:
                check(-.001 <= self.cfg.free_slide-val < self.cfg.stroke_trip, 'P travel')
            else:
                center = self.cfg.center_x if i == 2 else self.cfg.center_y
                check(abs(val-center) < self.cfg.angle_trip, 'passive angle')
            self.feedback.put(i, msg.header, val)
        except Trip as exc:
            self._fault(str(exc))

    def _tcp(self, msg):
        try:
            p, r = msg.pose.position, msg.pose.orientation
            pose = ((p.x, p.y, p.z), (r.x, r.y, r.z, r.w))
            check(msg.header.frame_id == 'base' and valid_pose(pose), 'bad tool0 feedback')
            self.feedback.put('tcp', msg.header, pose)
        except Trip as exc:
            self._fault(str(exc))

    def _on_timer(self):
        if self.state in (Phase.FAULT, Phase.FINISHED):
            return
        try:
            now = time.monotonic()
            self.stamp = self.get_clock().now()
            live = self.status_at is not None and now-self.status_at < .20
            try:
                subscribers = self.cmd.get_subscription_count() if live else 'unchecked'
                check(live and subscribers >= 1, 'servo unavailable')
                self.joints, self.actual = self.feedback.read(self.stamp.nanoseconds*1.e-9, now)
            except Trip as exc:
                if self.started is not None:
                    raise
                reason = str(exc)
                if not live:
                    reason = 'no servo heartbeat' if self.status_at is None else 'stale servo heartbeat'
                elif subscribers < 1:
                    reason = 'no tool0 subscriber'
                self._log_wait(reason, now, subscribers)
                self.ready_at = None
                self.free_samples.clear()
                return
            pose = compose_transform(self.actual, tool_tip(*self.joints))
            self.current_pose = PoseState(*pose)
            if self.started is None:
                check(abs(self.latest_wrench[2]) < 2. and
                      abs(self.cfg.free_slide-self.joints[0]) < .001, 'not unloaded')
                self.free_samples.append(self.joints[0])
                if self.ready_at is None:
                    self.ready_at = now
                    if not self._window_resets:
                        self.get_logger().info(
                            f'V5 startup sampling 250 ms slide_mm={self.joints[0]*1000:.4f} '
                            f'comp_Fz_N={self.latest_wrench[2]:.4f}')
                if now-self.ready_at < .25:
                    return
                check(max(self.free_samples)-min(self.free_samples) <= P_RESPONSE,
                      'slide not stationary at startup')
                self.cfg = replace(self.cfg, free_slide=median(self.free_samples))
                self.controller = CooperativeControl(self.cfg)
                self.get_logger().info(
                    f'P unloaded reference {self.cfg.free_slide:.6f} m '
                    f'samples={len(self.free_samples)} resets={self._window_resets} '
                    f'comp_Fz_N={self.latest_wrench[2]:.4f} '
                    f'{self.feedback.timing(self.stamp.nanoseconds*1.e-9, now)}')
                self.started = now
                self.last_time = now-1./self.publish_rate
                self.controller.step('approach', 1./self.publish_rate, pose, self.joints,
                                     self.latest_wrench, 0.)
            self.delta = now-self.last_time
            self.last_time = now
            check(0. < self.delta <= self.cfg.max_gap, 'controller timer gap')
            if self.state == Phase.CONTACT_SETTLE:
                timeout = self.target_contact_force/self.force_ramp_rate + 15.
                if self.controller.phase == self.state.value and self.controller.elapsed >= timeout:
                    raise Trip('settle timeout '+self._settle_summary())
            previous = self.state
            self._run_cycle(self.delta)
            if previous == Phase.CONTACT_SETTLE and self.state == Phase.CONTACT_SCAN:
                self.get_logger().info('V5 load stable '+self._settle_summary())
        except (ValueError, ArithmeticError, TypeError, RuntimeError) as exc:
            phase = self.state.value
            self._fault(str(exc))
            if self.controller is not None and self.controller.failed:
                self._log_trip_frame(phase, now)
            elif str(exc) in ('feedback skew', 'stale/future feedback', 'feedback receipt timeout'):
                timing = self.feedback.timing(self.stamp.nanoseconds*1.e-9, now)
                self.get_logger().error(f'V5 feedback fault phase={phase} {timing}')
            elif self.started is None and 'force' in self.feedback.samples and 1 in self.feedback.samples:
                span = max(self.free_samples)-min(self.free_samples) if self.free_samples else 0.
                self.get_logger().error(
                    f'V5 startup slide_mm={self.feedback.samples[1][2]*1000:.4f} '
                    f'ref_mm={self.cfg.free_slide*1000:.4f} slide_span_mm={span*1000:.4f} '
                    f'comp_Fz_N={self.latest_wrench[2]:.4f}')

    def _publish_pose_twist_accel(self, pose, linear, angular):
        if self.state == Phase.FAULT:
            return
        plan = pose.position, pose.orientation_xyzw
        self.out = self.controller.step(self.state.value, self.delta, plan, self.joints,
                                        self.latest_wrench, self.contact_force_ref)
        o = self.out
        msg = PoseStamped()
        msg.header.frame_id = 'base'
        msg.header.stamp = self.stamp.to_msg()
        p, r = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = o.tool[0]
        r.x, r.y, r.z, r.w = o.tool[1]
        self.cmd.publish(msg)
        self.diag.publish(Float64MultiArray(data=[
            self.stamp.nanoseconds*1.e-9, o.compression, o.reference, o.offset, o.speed,
            o.force, self.contact_force_ref, o.moment, o.side, *o.angles, *o.correction,
            float(o.centering), float(o.limited), float(o.settled)]))
        super()._publish_pose_twist_accel(pose, linear, angular)

    def _publish_target_control_wrench(self, dt):
        # Do not accumulate a larger setpoint while waiting for contact to recover.
        if (self.state == Phase.CONTACT_SETTLE and not self.controller.seated_once
                and -self.latest_wrench[2] < MIN_CONTACT_FORCE):
            dt = 0.
        super()._publish_target_control_wrench(dt)

    def _prepare_contact_path(self):
        # Only the shifted start point is needed until the final hold pose is known.
        self._contact_origin = tuple(
            x + self.delta_c * a for x, a in zip(self.path_points[0].position, self._path_axes[0]))

    def _start_contact_scan(self, scan_start_pose):
        axes, delta = self._path_axes, self.delta_c
        offset = tuple(x - y for x, y in zip(scan_start_pose.position, self._contact_origin))

        def aligned(index, point):
            # Same order as apply_contact_offset followed by align_contact_path_start.
            position = tuple(x + delta * a + shift
                             for x, a, shift in zip(point.position, axes[index], offset))
            orientation = scan_start_pose.orientation_xyzw if index == 0 else point.orientation_xyzw
            return PoseState(position, orientation)

        self.trajectory = PathMapTrajectory(
            waypoints=self.path_points, start_pose=scan_start_pose,
            max_linear_speed=self.max_linear_speed, max_angular_speed=self.max_angular_speed,
            loop_path=False, waypoint_transform=aligned)

    def _settle_summary(self):
        o = self.out
        return (f'target_N={self.target_contact_force:.2f} filtered_N={o.force:.3f} '
                f'compression_mm={o.compression*1000:.4f} limited={o.limited} '
                f'mechanical_ready={o.settled} stable_s={self.contact_settle_stable_time:.3f}')

    def _settle_ready(self):
        # The base class requires a completed ramp and the configured raw force
        # tolerance. It resets stable_time on ANY failed condition, even when
        # short-circuiting before this method. Start a fresh range on that edge.
        o = self.out
        target = self.target_contact_force
        if (not o.settled or abs(-self.latest_wrench[2]-target) > SETTLE_ERROR_N
                or abs(o.force-target) > SETTLE_ERROR_N):
            return False
        if self.contact_settle_stable_time == 0.:
            self._settle_min = self._settle_max = o.force
        else:
            self._settle_min = min(self._settle_min, o.force)
            self._settle_max = max(self._settle_max, o.force)
        return self._settle_max-self._settle_min <= SETTLE_SPAN_N

    def _start_retract(self, final_pose, goal):
        self.trajectory = None
        self._ensure_trajectory([goal], loop_path=False, start_pose=final_pose)

    def _retract_ready(self, dt):
        self.retract_wait += dt
        check(self.retract_wait < 2., 'retraction not confirmed')
        dx, da = distance(self.out.tool, self.actual)
        return (self.retract_wait >= .15 and dx < .002 and da < .01
                and abs(self.latest_wrench[2]) < 3. and self.out.compression < .001)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CooperativeScan()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
