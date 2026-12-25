"""Stamped base -> tool0 only. One scan per process. No TF lookup or implicit restart."""
import math
import time
import traceback

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def rotation_distance(a, b):
    def quat(v):
        n = math.hypot(*v)
        scale = math.sin(n/2)/n if n else .5
        return (*[scale*x for x in v], math.cos(n/2))

    dot = sum(x*y for x, y in zip(quat(a), quat(b)))
    return 2.*math.acos(min(1., abs(dot)))


def target_from_pose(pose):
    p, r = pose.position, pose.orientation
    q = r.x, r.y, r.z, r.w
    if not all(map(math.isfinite, (p.x, p.y, p.z, *q))) or abs(math.hypot(*q)-1) > .001:
        raise ValueError('invalid command')
    norm = math.hypot(*q[:3])
    scale = 2*math.atan2(norm, r.w)/norm if norm else 0.
    return [p.x, p.y, p.z, *[scale*x for x in q[:3]]]


def check_delta(a, b, linear, angular):
    if (len(b) != 6 or not all(map(math.isfinite, b))
            or math.dist(a[:3], b[:3]) > linear
            or rotation_distance(a[3:], b[3:]) > angular):
        raise ValueError('tool0 mismatch or discontinuity')


class ServoGuard:
    """Single-threaded callbacks. Check sender and receiver clocks on every resend."""

    def __init__(self, control, receive, lookahead, gain, logger=None):
        self.logger = logger
        self.c, self.r = control, receive
        self.lookahead, self.gain = lookahead, gain
        self.status = 'ready'
        self.enabled = False
        self.phase = None
        self.target = None
        self.terminal = False
        self.timeout = .05
        self.attempted = False

    def stop(self, reason, *, cause=None):
        if self.terminal:
            return
        self.terminal, self.target = True, None
        self.status = reason
        result = 'not_attempted'
        if self.attempted:
            try:
                if self.c.servoStop():
                    result = 'true'
                else:
                    result = 'false'
                    self.status = 'fault:servoStop returned false'
            except Exception as exc:
                result = repr(exc)
                self.status = 'fault:servoStop failed ' + str(exc)

        # Stop first. Keep the initiating fault even if servoStop changes the status.
        if self.logger is not None and self.status.startswith('fault:'):
            message = (f'V5 servo stop phase={self.phase} first_reason={reason!r} '
                       f'servoStop={result}')
            if cause is not None:
                message += '\n' + ''.join(traceback.format_exception(cause)).rstrip()
            self.logger.error(message)

    def state(self, phase):
        phases = ('approach', 'pre_contact', 'contact_settle', 'contact_scan',
                  'retract', 'finished')
        expected = 0 if self.phase is None else phases.index(self.phase)+1
        if self.terminal:
            return
        if expected >= len(phases) or phase != phases[expected]:
            self.stop('fault:unexpected or fault state ' + phase)
            return
        self.phase = phase
        self.enabled = True
        if phase == 'finished':
            self.stop('finished')

    def accept(self, msg, now, mono):
        if self.terminal:
            return
        try:
            t = msg.header.stamp.sec+msg.header.stamp.nanosec*1.e-9
            if (not self.enabled or msg.header.frame_id != 'base' or t <= 0.
                    or not 0. <= now-t <= self.timeout):
                raise ValueError('unarmed, wrong frame or stale command')
            target = target_from_pose(msg.pose)
            if self.target is not None:
                dt = t-self.stamp
                if not 0 < dt <= self.timeout or not 0 <= mono-self.receipt <= self.timeout:
                    raise ValueError('command time discontinuity')
                check_delta(target, self.target, min(.003, .09*dt+.0003), .12*dt+.001)
            self.target, self.stamp, self.receipt = target, t, mono
        except Exception as exc:
            self.stop('fault:' + str(exc), cause=exc)

    def tick(self, now, mono):
        if self.target is None or self.terminal:
            return
        try:
            if not (0 <= mono-self.receipt <= self.timeout and 0 <= now-self.stamp <= self.timeout):
                raise ValueError('command watchdog')
            if not (self.c.isConnected() and self.r.isConnected()):
                raise ValueError('RTDE connection')
            first = not self.attempted
            check_delta(self.target, self.r.getActualTCPPose(),
                        .002 if first else .008, .01 if first else .05)
            self.attempted = True
            if not self.c.servoL(self.target, .15, .1, .002, self.lookahead, self.gain):
                raise ValueError('servoL rejected')
            self.status = 'running'
        except Exception as exc:
            self.stop('fault:' + str(exc), cause=exc)


class CooperativeServo(Node):
    def __init__(self):
        super().__init__('cooperative_servo')
        import rtde_control
        import rtde_receive

        ip = self.declare_parameter('robot_ip', '').value
        lookahead = self.declare_parameter('lookahead_time', .03).value
        gain = self.declare_parameter('gain', 200.).value
        if not ip or not .03 <= lookahead <= .2 or not 100. <= gain <= 2000.:
            raise ValueError('invalid servo settings')
        self.c = rtde_control.RTDEControlInterface(ip)
        self.r = None
        try:
            self.r = rtde_receive.RTDEReceiveInterface(ip)
            if not (self.c.isConnected() and self.r.isConnected() and self.c.setTcp([0.]*6)):
                raise RuntimeError('RTDE or zero TCP initialization failed')
            self.guard = ServoGuard(self.c, self.r, lookahead, gain, self.get_logger())
            self.debug = self.create_publisher(Pose, '/arm_desired_pose_tool0', 1)
            self.status = self.create_publisher(String, '/scan/cooperative/servo_status', 1)
            self.create_subscription(
                String, '/contact_scan/state', self._state,
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(PoseStamped, '/scan/cooperative/tool0', self._cmd, 1)
            self.create_timer(.002, self._tick)
            self.create_timer(.05, self._heartbeat)
        except Exception:
            self._close()
            raise

    def _now(self):
        return self.get_clock().now().nanoseconds*1.e-9

    def _state(self, msg):
        self.guard.state(msg.data)
        self._heartbeat()

    def _heartbeat(self):
        if self.guard.enabled or self.guard.terminal:
            self.status.publish(String(data=self.guard.status))

    def _cmd(self, msg):
        self.guard.accept(msg, self._now(), time.monotonic())
        if not self.guard.terminal:
            self.debug.publish(msg.pose)
        else:
            self._heartbeat()

    def _tick(self):
        if self.guard.terminal or self.guard.target is None:
            return
        if self.count_publishers('/scan/cooperative/tool0') != 1:
            self.guard.stop('fault:command publisher count')
        else:
            self.guard.tick(self._now(), time.monotonic())
        if self.guard.terminal:
            self._heartbeat()

    def _close(self):
        try:
            self.c.stopScript()
        finally:
            self.c.disconnect()
            if self.r:
                self.r.disconnect()

    def destroy_node(self):
        self.guard.stop('shutdown')
        self._close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CooperativeServo()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
