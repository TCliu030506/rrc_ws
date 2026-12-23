"""Offline V5 controller-in-the-loop and measurement replay. No ROS graph or RTDE."""
import argparse
from collections import deque
from dataclasses import replace
from itertools import product
from math import asin, atan2, cos, exp, hypot, pi, sin
from pathlib import Path

import numpy as np
import pandas as pd

from ultra_scanning_system.asm_ee_command_math import (
    IDENTITY_QUAT, compose_transform, conjugate_quat, invert_transform, multiply_quat,
    normalize_quat, rotate_vector,
)
from ultra_scanning_system.cooperative_control import (
    CooperativeControl, Settings, Trip, clip, sensor_tip, tool_tip,
)

PLAN = ((0., 0., 0.), IDENTITY_QUAT)
EMPTY = (0.,)*6
MOUNT = tool_tip(.05, 0., 0.)[1]


def initialise(cfg, joints):
    control = CooperativeControl(cfg)
    for phase in ('approach', 'pre_contact'):
        control.step(phase, .005, PLAN, joints, EMPTY, 0.)
    return control


def replay(path, out, start=None):
    # Replay the recorded sensor stream with a fixed plan to isolate controller corrections.
    g = pd.read_csv(path)
    s0 = np.median(g.s[g.load_time < -6])*.001
    g = g[(g.load_time >= 0) & (g.t <= 134.17)]
    label = 'full' if start is None else 'from'+str(start)
    if start is not None:
        g = g[g.t >= start]
    cfg = Settings(free_slide=s0)
    control = initialise(cfg, (s0, *np.deg2rad(g.iloc[0][['rx', 'ry']])))
    if start is not None:
        # Separate diagnostic window. Initialise ONLY from the first observation.
        control.qref = s0-g.iloc[0].s*.001
        control.force = g.iloc[0].F
        control.last = invert_transform(tool_tip(s0-control.qref, *control.initial))
        if start >= 0:
            # Seed phase history, no sample from the future. Do not clear trips within a run.
            control.phase = 'contact_settle'
    rows = []
    reason = 'window ended'
    for r in g.itertuples():
        phase = 'contact_settle' if r.t < 0 else 'contact_scan'
        try:
            o = control.step(phase, .01, PLAN, (r.s*.001, r.rx*pi/180, r.ry*pi/180),
                             (r.fx, r.fy, -r.F, r.tx, r.ty, r.tz), max(0., r.ref))
        except Trip as exc:
            reason = str(exc)
            break
        rows.append((r.t, r.F, r.ref, o.compression*1000, o.reference*1000, o.offset*1000,
                     r.rx, r.ry, *np.rad2deg(o.correction), o.moment, o.side, o.limited,
                     o.centering, o.settled))
    df = pd.DataFrame(rows, columns='t F target q qref u rx ry cx cy moment side limited center settled'.split())
    df.to_csv(out/(label+'_'+path.name), index=False)
    print(path.name, label, round(r.t, 3), reason, 'q', round(s0*1e3-r.s, 3),
          'max |correction| deg', df[['cx', 'cy']].astype(float).abs().max().round(3).tolist(),
          'center active %', round(100*df.center[df.t >= 0].mean(), 1))
    return reason


def wrench(joints, xyz):
    (x, y, z), _ = sensor_tip(*joints)
    a, b, c = xyz
    return a, b, c, y*c-z*b, z*a-x*c, x*b-y*a


def smooth(t):
    return .5-.5*cos(pi*max(0., min(t, 1.)))


def simulate(center, lag, k, fc, tau_angle, *, dt=.005, save=None, ke=80., height=1.,
             damping=Settings().damping):
    # Distances to the contact plane in mm. Servo rotation is tracked in SO(3).
    cfg = Settings() if center else replace(Settings(), center_gain=1.e-12)
    cfg = replace(cfg, damping=damping)
    joints = (.05, 0., 0.)
    control = initialise(cfg, joints)
    pos, rot = invert_transform(tool_tip(*joints))
    pos = (pos[0], pos[1], pos[2]+.005/ke)
    commands = deque([(pos, rot)]*max(1, round(lag/dt)))
    obs = deque([(joints, wrench(joints, (0., 0., -5.)))]*max(1, round(.01/dt)))
    q = ax = ay = stable = 0.
    # Contact model uses the gravity-inclusive intercept in the compensated signal.
    b0 = 8.74
    a = 1.-exp(-dt/.02)
    scan = None
    rows = []
    trip = ''
    for i in range(round(72/dt)):
        t = i*dt
        clock = t-scan if scan is not None else -1.
        target = min(25., 5.+.5*t)
        plan = ((0., 0., .005/ke), IDENTITY_QUAT)
        try:
            o = control.step('contact_scan' if scan is not None else 'contact_settle',
                             dt, plan, *obs.popleft(), target)
        except Trip as exc:
            trip = str(exc)
            break
        stable = stable+dt if target == 25. and o.settled else 0.
        if scan is None and stable >= .5:
            scan = t+dt
        commands.append(o.tool)
        cp, cr = commands.popleft()
        pos = tuple(x+a*(y-x) for x, y in zip(pos, cp))
        rot = normalize_quat(tuple(x+a*(y-x) for x, y in zip(rot, cr)))
        # A local surface whose normal tilts about both axes under the scan point.
        ramp = smooth((clock-2)/2)-smooth((clock-17)/2)
        sx, sy = .066*ramp, -.050*ramp
        h = height*(smooth((clock-8)/.5)-smooth((clock-8.5)/.5))
        normal = (sin(sy), -sin(sx)*cos(sy), cos(sx)*cos(sy))
        mount = multiply_quat(rot, MOUNT)
        nx, ny, nz = rotate_vector(conjugate_quat(mount), normal)
        g = 1.-exp(-dt/tau_angle)
        ax += g*(atan2(-ny, nz)-ax)
        ay += g*(asin(clip(nx, 1.))-ay)
        free, _ = compose_transform((pos, rot), tool_tip(.05, ax, ay))
        penetration = h+1000*sum(x*y for x, y in zip(free, normal))
        # Implicit friction + spring + contact compliance. q >= 0, no tensile contact.
        viscous = .04
        drive = ke*nz*(penetration-q*nz)-b0-k*q
        slope = ke*nz*nz+k+viscous/dt
        dq = (drive-clip(drive, fc))/slope
        q = max(0., q+dq)
        load = ke*max(0., penetration-q*nz)
        joints = (.05-q*.001, ax, ay)
        obs.append((joints, wrench(joints, (load*nx, load*ny, -load*nz))))
        tip, _ = compose_transform((pos, rot), tool_tip(*joints))
        rows.append((t, clock, target, load*nz, q, o.reference*1000, o.offset*1000,
                     ax*180/pi, ay*180/pi, *(x*180/pi for x in o.correction),
                     1000*hypot(*tip[:2]), float(o.centering)))
        if clock >= 27.:
            break
    df = pd.DataFrame(rows, columns='t clock target F q qref u rx ry cx cy lateral center'.split())
    if save:
        df.to_csv(save, index=False)
    plateau = df[df.clock.between(12, 16)]
    s = df[df.clock >= 0]
    if scan is None and not trip:
        trip = 'settle timeout'
    return dict(center=center, D=damping, lag=lag, k=k, fc=fc, tau=tau_angle, dt=dt, ke=ke,
                scan=scan, trip=trip, last=df.t.iloc[-1], peak=df.F.max(), qmax=df.q.max(),
                Fmin=df.F.min(), rmse=np.mean((s.F-25.)**2)**.5,
                tilt=np.mean(plateau.rx**2+plateau.ry**2)**.5, lateral=s.lateral.max(),
                tail=np.mean((s.F[s.clock>=23]-25.)**2)**.5,
                residual=hypot(df.rx.iloc[-1], df.ry.iloc[-1]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--replay-only', action='store_true')
    parser.add_argument('--damping-only', action='store_true')
    args = parser.parse_args()
    out = args.folder
    if args.damping_only:
        results = []
        for lag, ke, d in product([.045, .070], [80., 200., 30.], [1500., 2500., 4000., 6000.]):
            result = simulate(True, lag, 1.392, 2.515, .08, ke=ke, damping=d)
            results.append(result)
            print(lag, ke, d, *[result[k] for k in ['trip','scan','peak','rmse','tail']])
        pd.DataFrame(results).to_csv(out/'damping.csv', index=False)
        return
    for n in (15, 25):
        for start in (None, -12, 0, 125):
            replay(out/f'sync{n}.csv', out, start)
    if args.replay_only:
        return
    rows = []
    for c in (False, True):
        r = simulate(c, .045, 1.392, 2.515, .08, save=out/f'model_{int(c)}.csv')
        print('nominal', r)
        rows.extend([r, simulate(c, .045, 1.392, 2.515, .08, dt=.0025)])
    for cfg in product([False, True], [.030, .070], [1.35, 1.42], [1.88, 2.52], [.04, .15]):
        rows.append(simulate(*cfg))
    for ke in (30., 200.):
        for lag in (.03, .07):
            rows.append(simulate(True, lag, 1.392, 2.515, .08, ke=ke))
    grid = pd.DataFrame(rows)
    grid.to_csv(out/'grid.csv', index=False)
    print(grid.groupby(['center', 'trip']).size())
    print(grid[(grid.dt == .005) & (grid.trip == '')].groupby('center')[
        ['peak', 'rmse', 'qmax', 'tilt', 'lateral', 'residual']].median().round(4))


if __name__ == '__main__':
    main()
