"""V5 contact controller. All inputs and parameters are in SI, quaternions xyzw."""
import math
from dataclasses import dataclass, fields

from .asm_ee_command_math import (
    IDENTITY_QUAT, Transform, compose_transform, conjugate_quat, multiply_quat, rotate_vector,
)
from .asm_tool_kinematics import default_dynamic_transforms, default_static_transforms


MIN_CONTACT_FORCE = 3.0
INITIAL_HOLD_SECONDS = 0.50
CONTACT_LOSS_SECONDS = 0.10
# A detectable slide response is distinct from the full entry gain transition.
P_RESPONSE = 0.0001  # m, maximum unloaded calibration span
SEATED_COMPRESSION = 0.001
FULL_UNLOAD_EXCESS = 4.0  # N above the current ramp reference


class Trip(ValueError):
    """A latched end of the current scan is required."""


def check(condition, reason):
    if not condition:
        raise Trip(reason)


def valid_pose(pose):
    p, r = pose
    return (len(p) == 3 and len(r) == 4 and all(map(math.isfinite, (*p, *r)))
            and abs(math.hypot(*r) - 1.) < .001)


def distance(a, b):
    dot = abs(sum(x*y for x, y in zip(a[1], b[1])))
    return math.dist(a[0], b[0]), 2*math.acos(min(1., dot))


def _spec(t):
    return t.xyz, t.quat_xyzw


_FIXED = {t.child: _spec(t) for t in default_static_transforms('tool0', 5)}
_TOOL_SENSOR = compose_transform(_FIXED['asm_base'], _FIXED['asm_force_sensor_link'])


def sensor_tip(s, rx, ry):
    t = _FIXED['asm_tool_base_link']
    for joint in default_dynamic_transforms(s, rx, ry, asm_version=5):
        t = compose_transform(t, _spec(joint))
    return compose_transform(t, _FIXED['asm_ee_site'])


def tool_tip(s, rx, ry):
    return compose_transform(_TOOL_SENSOR, sensor_tip(s, rx, ry))


def tip_moment(joints, wrench):
    """Translate torque to the probe centre, then rotate sensor components into tip axes."""
    (x, y, z), r = sensor_tip(*joints)
    fx, fy, fz, tx, ty, tz = wrench
    return rotate_vector(conjugate_quat(r), (
        tx - (y*fz - z*fy), ty - (z*fx - x*fz), tz - (x*fy - y*fx)))


def clip(x, bound):
    return max(-bound, min(bound, x))


def lowpass(y, x, dt, tau):
    return y + (x-y)*(-math.expm1(-dt/tau))


@dataclass(frozen=True)
class Settings:
    free_slide: float = .050
    center_x: float = 0.
    center_y: float = 0.
    stroke_warn: float = .016
    stroke_trip: float = .020
    angle_warn: float = .105
    angle_trip: float = math.radians(15.)
    side_warn: float = 9.
    side_trip: float = 30.
    moment_warn: float = 5.
    moment_trip: float = 5.0
    force_trip: float = 50.
    mass: float = 5.
    damping: float = 6000.
    stiffness: float = 10.
    force_tau: float = .005
    z_limit: float = .030
    z_speed: float = .010
    entry_factor: float = .05
    reference_tau: float = 1.
    reference_speed: float = .002
    freeze_time: float = 2.
    angle_tau: float = .40
    center_gain: float = .35
    deadband: float = .00873
    center_speed: float = .00873
    center_limit: float = .0873
    rx_track_limit: float = math.radians(10.)
    rx_track_speed: float = math.radians(1.)
    lever_tau: float = .15
    lever_speed: float = .075
    max_gap: float = .050
    max_skew: float = .05

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            check(math.isfinite(value), field.name)
            if field.name not in ('center_x', 'center_y', 'stiffness'):
                check(value > 0., field.name)
        check(.045 <= self.free_slide <= .055 and
              .001 < self.stroke_warn < self.stroke_trip < .040, 'stroke settings')
        check(max(abs(self.center_x), abs(self.center_y)) < self.angle_warn and
              self.rx_track_limit < self.angle_trip
              and self.deadband < self.angle_warn < self.angle_trip < .5, 'angle settings')
        check(self.side_warn < self.side_trip and self.moment_warn <= self.moment_trip,
              'load settings')
        check(0 <= self.stiffness and self.entry_factor <= 1. and self.max_gap <= .1
              and self.max_skew <= self.max_gap and self.z_limit <= .04
              and self.z_speed <= .01 and self.force_trip <= 50., 'control settings')


@dataclass(frozen=True)
class Output:
    tool: Transform
    compression: float
    reference: float
    offset: float
    speed: float
    force: float
    moment: float
    side: float
    angles: tuple
    correction: tuple
    centering: bool
    limited: bool
    settled: bool


class CooperativeControl:
    """One instance per run. No state is reset after a fault or retraction."""

    def __init__(self, cfg):
        self.c = cfg
        self.phase = None
        self.failed = False
        self.seated_once = False
        self.u = self.v = self.qref = self.elapsed = self.lost = self.overload = 0.
        self.correction = [0., 0.]
        self.last = None

    def step(self, phase, dt, plan, joints, wrench, target):
        check(not self.failed, 'controller fault latched')
        try:
            return self._step(phase, dt, plan, joints, wrench, target)
        except (ValueError, ArithmeticError, TypeError):
            self.failed = True
            raise

    def _step(self, phase, dt, plan, joints, wrench, target):
        c = self.c
        check(0 < dt <= c.max_gap and valid_pose(plan), 'invalid pose or timer interval')
        check(all(map(math.isfinite, (*joints, *wrench, target)))
              and 0 <= target < c.force_trip, 'invalid feedback or target')
        paths = ('approach', 'pre_contact', 'contact_settle', 'contact_scan', 'retract')
        if self.phase != phase:
            index = 0 if self.phase is None else paths.index(self.phase)+1
            check(index < len(paths) and phase == paths[index], 'unexpected scan phase')
            self.phase, self.elapsed = phase, 0.
        s, ax, ay = joints
        f, side = -wrench[2], math.hypot(*wrench[:2])
        q = c.free_slide - s
        angles = (ax-c.center_x, ay-c.center_y)
        tilt = max(map(abs, angles))
        check(-.001 <= q < c.stroke_trip, 'P travel')
        check(tilt < c.angle_trip, 'passive angle')
        check(-5. < f < c.force_trip, 'axial force')
        check(side < c.side_trip, 'lateral force')
        moment = math.hypot(*tip_moment(joints, wrench)[:2])
        check(moment < c.moment_trip, 'tip moment')
        if self.last is None:
            check(abs(q) < .001 and abs(f) < 2., 'start requires unloaded slide')
            self.initial = (ax, ay)
            self.lever = [ax, ay]
            self.filtered_y = angles[1]
            self.qref = q
            self.force = f
        if phase == 'approach':
            check(f < 5. and q < .0015, 'unexpected contact in approach')
        self.force = lowpass(self.force, f, dt, c.force_tau)
        self.elapsed += dt
        active = phase in ('contact_settle', 'contact_scan')
        scanning = phase == 'contact_scan'
        # Angle and lateral warnings remain visible in diagnostics and inhibit
        # push and centering. Only travel and moment contribute to the timer.
        timed_limit = q >= c.stroke_warn or moment >= c.moment_warn
        limited = timed_limit or tilt >= c.angle_warn or side >= c.side_warn
        self.overload = self.overload+dt if active and timed_limit else 0.
        if self.overload >= .25:
            raise Trip(f'sustained limit q={q:.5f} m tilt={tilt:.4f} rad '
                       f'side={side:.2f} N moment={moment:.3f} Nm')
        # A momentary 5 N crossing can precede spring compression. Never extend
        # the loss interval again after the slide has been loaded, even if it opens.
        if active and q >= SEATED_COMPRESSION:
            self.seated_once = True
        initial = phase == 'contact_settle' and not self.seated_once
        self.lost = self.lost+dt if active and f < MIN_CONTACT_FORCE else 0.
        loss_time = INITIAL_HOLD_SECONDS if initial else CONTACT_LOSS_SECONDS
        check(self.lost < loss_time, 'contact lost')
        if initial and self.lost > 0.:
            # Hold the whole tool command including the lever compensation.
            self.v = 0.
            return Output(self.last, q, self.qref, self.u, self.v, self.force, moment,
                          side, angles, tuple(self.correction), False, limited, False)
        contact_ok = scanning and q > .001 and f >= 5. and abs(target-f) < 4.
        # Only Rx tracking may continue through Rx and lateral warnings.
        track_rx = contact_ok and not timed_limit and abs(angles[1]) < c.angle_warn
        center_ry = contact_ok and not limited
        if active:
            # Before spring compression a small command can change force sharply.
            # Apply the same entry gain in both directions for small errors.
            drive = target-self.force-c.stiffness*self.u
            blend = min(1., max(0., (q-.0001)/(SEATED_COMPRESSION-.0001)))
            gain = c.entry_factor+(1.-c.entry_factor)*blend*blend*(3.-2.*blend)
            if drive > 0.:
                drive *= gain
            elif initial and not limited:
                # Restore full unloading between +2 and +4 N. Respond to either
                # raw or filtered overload, including a receding peak.
                excess = max(f, self.force)-target
                release = min(1., max(0., 2.*excess/FULL_UNLOAD_EXCESS-1.))
                drive *= gain+(1.-gain)*release
            v = (c.mass*self.v+dt*drive)/(c.mass+c.damping*dt)
            self.v = clip(self.v+clip(v-self.v, 3.*dt), c.z_speed)
            inhibit = limited or f < MIN_CONTACT_FORCE or f >= target+FULL_UNLOAD_EXCESS
            if inhibit:
                self.v = min(0., self.v)
            self.u += self.v*dt
            check(abs(self.u) < c.z_limit, 'Z correction exhausted')
            fade = min(1., self.elapsed/c.freeze_time) if scanning else 0.
            # Do not turn a negative compression reading at the free stop
            # into an extra withdrawal, or advance to correct a negative zero.
            measured_q = max(q, min(0., self.qref)) if initial else q
            dq = clip((measured_q-self.qref)/c.reference_tau, c.reference_speed)
            self.qref += (min(0., dq) if inhibit else dq)*dt*(1.-fade*fade*(3.-2.*fade))
            for i, measured in enumerate((ax, ay)):
                change = lowpass(self.lever[i], measured, dt, c.lever_tau)-self.lever[i]
                self.lever[i] += clip(change, c.lever_speed*dt)
            self.filtered_y = lowpass(self.filtered_y, angles[1], dt, c.angle_tau)
            if track_rx:
                # Rx tracks the measured joint in the inverse transform:
                # initial_x - correction_x -> filtered Rx. No error integration.
                rx_target = clip(self.initial[0]-self.lever[0], c.rx_track_limit)
                self.correction[0] += clip(rx_target-self.correction[0], c.rx_track_speed*dt)
            if center_ry:
                e = self.filtered_y
                if abs(e) > c.deadband:
                    rate = clip(c.center_gain*(e-math.copysign(c.deadband, e)), c.center_speed)
                    self.correction[1] = clip(self.correction[1]+rate*dt, c.center_limit)
        else:
            self.v = 0.
        # Freeze all virtual geometry on retract. Do not invert measured TF again downstream.
        virtual = [a-b for a, b in zip(self.initial, self.correction)]
        length = c.free_slide-self.qref
        virtual_rot = tool_tip(length, *virtual)[1]
        rot = multiply_quat(plan[1], conjugate_quat(virtual_rot))
        lever = rotate_vector(rot, tool_tip(length, *self.lever)[0])
        tip = compose_transform(plan, ((0., 0., self.u), IDENTITY_QUAT))[0]
        command = tuple(x-y for x, y in zip(tip, lever)), rot
        check(valid_pose(command), 'bad tool command')
        if self.last is not None:
            dx, da = distance(self.last, command)
            check(dx <= .080*dt+1.e-6 and da <= .10*dt+1.e-6, 'tool command slew')
        self.last = command
        # The trajectory state machine already checks the configured force band
        # and dwell time. Only evaluate mechanical readiness here.
        settled = (phase == 'contact_settle' and not limited and self.lost == 0.
                   and q > P_RESPONSE and abs(self.v) <= .002
                   and abs(q-self.qref) < .002)
        return Output(command, q, self.qref, self.u, self.v, self.force, moment, side,
                      angles, tuple(self.correction), center_ry, limited, settled)
