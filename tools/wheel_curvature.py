"""Offline comparison of wheel yaw and GNSS antenna paths. See wheel-curvature-459.md."""
import argparse
from pathlib import Path

import numpy as np


def yaw_rate(angle_deg, speed):
    return -speed * np.tan(np.deg2rad(np.clip(angle_deg, -30, 30))) / 0.94


def nearest(times, source):
    right = np.searchsorted(source, times).clip(1, len(source) - 1)
    return right - (times - source[right - 1] < source[right] - times)


def read(root, session, topic, columns):
    path = root / f'{session}-{topic}.csv'
    a = np.loadtxt(path, delimiter=',', ndmin=2)
    if (len(a) < 2 or a.shape[1] != columns or not np.isfinite(a).all()
            or np.any(np.diff(a[:, 0]) < 0)):
        raise ValueError(f'Invalid or unsorted {path}')
    return a.T


def load(root, session, telemetry=False):
    fast = not telemetry and (root / f'{session}-samples.csv').exists()
    wheel = read(root, session, 'samples' if fast else 'drive', 4)
    cmd = read(root, session, 'cmd', 5)
    imu = read(root, session, 'imu', 2)
    return wheel, cmd, imu, 13 if fast else 7


def automatic(wheel, cmd):
    t, _, speed, valid = wheel
    u, v, _, source, brake = cmd
    i = nearest(t, u)
    return ((valid == 1) & (speed >= .55) & (np.abs(t - u[i]) <= .10)
            & (source[i] == 1) & (v[i] > .1) & (brake[i] == 0))


def windows(wheel, cmd, imu, minimum, shifts=(0.,)):
    """Return second, angle, speed, yaw, stable, clean, reversal and paired IMU means."""
    t, angle, speed, valid = wheel
    u, gyro = imu
    mask = automatic(wheel, cmd)
    aligned = []
    for shift in shifts:
        i = nearest(t + shift, u)
        mask &= np.abs(t + shift - u[i]) <= .08
        aligned.append(gyro[i])
    # Flag any brake, invalid reading, stop request or change in authority nearby.
    z, v, _, source, brake = cmd
    bad = np.sort(np.r_[t[valid != 1], z[(brake > 0) | (source != 1) | (v <= .1)]])
    rate = yaw_rate(angle, speed)
    index = np.flatnonzero(mask)
    rows = []
    for ix in np.split(index, np.flatnonzero(np.diff(np.floor(t[index]))) + 1):
        if len(ix) < minimum or np.ptp(t[ix]) < .65 or np.diff(t[ix]).max() > .25:
            continue
        second = np.floor(t[ix[0]])
        clean = np.searchsorted(bad, second - .3) == np.searchsorted(bad, second + 1.3)
        a, s = angle[ix], speed[ix]
        reversal = a.min() < -3 and a.max() > 3
        stable = clean and not reversal and a.std() < 2 and s.std() < .1
        rows.append([second, a.mean(), s.mean(), rate[ix].mean(), stable, clean,
                     reversal, *(g[ix].mean() for g in aligned)])
    return np.array(rows).reshape(-1, 7 + len(shifts)).T


def fit(w):
    curves = np.abs(w[1]) >= 8
    r, g = w[3, curves], w[7, curves]
    if not r.size or (r @ r) == 0:
        raise ValueError('No training curves')
    return (r @ g) / (r @ r)


def rms(x):
    return np.sqrt(np.mean(x ** 2))


def compare(label, w, gain, gyro_index=7):
    if not w.shape[1]:
        return
    t, a, _, r = w[:4]
    g = w[gyro_index]
    split = (np.diff(t) != 1) | (np.signbit(a[1:]) != np.signbit(a[:-1]))
    starts = np.r_[0, np.flatnonzero(split) + 1]
    delta = (r*gain - g)**2 - (r - g)**2
    improved = np.count_nonzero(np.add.reduceat(delta, starts) < 0)
    metrics = [x for k in (1, gain) for x in ((r*k-g).mean(), rms(r*k-g))]
    print(label, len(t), len(starts), *(f'{x:.5f}' for x in metrics), improved)


def report(name, w, gain):
    a, s = w[1:3]
    curve = np.abs(a) >= 8
    stable, clean, reversal = w[4:7].astype(bool)
    for label, mask in [
            ('curve', curve), ('left', curve & (a < 0)), ('right', curve & (a > 0)),
            ('slow', curve & (s < 1)), ('fast', curve & (s >= 1)),
            ('stable', curve & stable), ('clean', curve & clean & ~reversal),
            ('near_stop_or_invalid', ~clean), ('reversal', reversal),
            ('straight', np.abs(a) < 3), ('middle', ~curve & (np.abs(a) >= 3))]:
        compare(name + '/' + label, w[:, mask], gain)


def antenna(t, v, rate, arm):
    """Integrate at interval midpoints. Complex numbers represent planar positions."""
    dt = np.diff(t)
    distance = (v[1:] + v[:-1]) * .5 * dt
    yaw = np.r_[0., np.cumsum((rate[1:] + rate[:-1]) * .5 * dt)]
    steps = distance * np.exp(.5j * (yaw[:-1] + yaw[1:]))
    return np.r_[0j, np.cumsum(steps)] + arm * (np.exp(1j*yaw) - 1)


def path_errors(pred, obs):
    """Align origin and initial one-second chord only. Never scale or fit the end."""
    obs = obs - obs[0]
    pred = pred - pred[0]
    rotation = np.angle(obs[2]) - np.angle(pred[2])
    aligned = pred * np.exp(1j*rotation)
    turn = np.angle((aligned[-1] - aligned[-3]) * np.conj(obs[-1] - obs[-3]))
    return abs(aligned[-1] - obs[-1]), np.degrees(turn)


def paths(wheel, cmd, fix, gain, arm=.66+.20j, shift=0.):
    """Use disjoint four-second blocks with uninterrupted forward motion and RTK."""
    t, a, v, _ = wheel
    u, x, y, good = fix
    u = u + shift
    ok = automatic(wheel, cmd)
    # A stop between wheel samples can escape nearest-command matching.
    z_cmd, requested, _, source, brake = cmd
    interrupted = z_cmd[(source != 1) | (requested <= .1) | (brake != 0)]
    rate = yaw_rate(a, v)
    rows = []
    start = 0
    while start + 8 < len(u):
        i = start
        start += 1
        sl = slice(i, i+9)
        z = u[sl]
        if not (np.all(good[sl] == 1) and np.all((np.diff(z) >= .3) & (np.diff(z) <= .7))):
            continue
        if interrupted.searchsorted(z[0]) < interrupted.searchsorted(z[-1], side='right'):
            continue
        lo, hi = np.searchsorted(t, z[[0, -1]])
        if lo == 0 or hi == len(t):
            continue
        ix = slice(lo-1, hi+1)
        if not ok[ix].all() or np.diff(t[ix]).max() > .20:
            continue
        obs = x[sl] + 1j*y[sl]
        if min(abs(obs[2]-obs[0]), abs(obs[-1]-obs[-3])) < .5:
            continue
        times = np.r_[z[0], t[lo:hi], z[-1]]
        speed = np.interp(times, t, v)
        omega = np.interp(times, t, rate)
        errors = []
        for k in (1., gain):
            trace = antenna(times, speed, k*omega, arm)
            errors.extend(path_errors(np.interp(z, times, trace), obs))
        rows.append([np.max(abs(a[ix])), *errors])
        start = i + 8
    return np.array(rows).reshape(-1, 5).T


def speed_check(w, gps, fix, arm=.66+.20j):
    """Compare mean Hall with raw antenna speed on stable seconds only.

    Estimate center speed from |v_ant|² = (v - omega*y)² + (omega*x)².
    The lever-arm correction uses the gyro, so it is diagnostic only.
    """
    u, east, north = gps
    j = nearest(u, fix[0])
    usable = (np.abs(fix[0, j] - u) <= .08) & (fix[3, j] == 1)
    rows = []
    for sec, angle, speed, rate, stable, _, _, gyro in w.T:
        ix = usable & (u >= sec) & (u < sec+1)
        if not stable or ix.sum() < 2:
            continue
        raw = np.hypot(east[ix], north[ix])
        square = raw**2 - (gyro*arm.real)**2
        if square.min() <= 0:
            continue
        center = np.sqrt(square).mean() + gyro*arm.imag
        rows.append([angle, speed, raw.mean(), center, rate, rate*center/speed, gyro])
    return np.array(rows).reshape(-1, 7).T


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('train')
    parser.add_argument('test', nargs='+')
    args = parser.parse_args()
    if len(set([args.train, *args.test])) != 1 + len(args.test):
        parser.error('Training and validation sessions must be distinct')
    root = args.directory
    train = windows(*load(root, args.train))
    gain = fit(train)
    print('k', gain)
    print('session/group windows runs bias_1 rms_1 bias_k rms_k [rad/s] runs_improved')
    report(args.train, train, gain)
    shifts = (-.1, 0., .1, .2)
    validation, paired = [], []
    for name in args.test:
        inputs = load(root, name)
        validation.append(windows(*inputs))
        report(name, validation[-1], gain)
        common = windows(*inputs, shifts=shifts)
        paired.append(common)
        for i, shift in enumerate(shifts):
            compare(f'{name}/shift{shift}', common[:, abs(common[1]) >= 8], gain, 7+i)
        if (root / f'{name}-fix.csv').exists():
            fix = read(root, name, 'fix', 4)
            if (root / f'{name}-gps.csv').exists():
                gps = read(root, name, 'gps', 3)
                speeds = speed_check(validation[-1], gps, fix)
                for label, mask in [('curve', abs(speeds[0]) >= 8), ('straight', abs(speeds[0]) < 3)]:
                    if mask.any():
                        _, hall, raw, center, rate, corrected, gyro = speeds[:, mask]
                        print(name, label, 'N hall raw center [m/s] RMS hall center k*hall [rad/s]',
                              mask.sum(), *(round(float(x), 5) for x in (
                                  hall.mean(), raw.mean(), center.mean(), rms(rate-gyro),
                                  rms(corrected-gyro), rms(gain*rate-gyro))))
            p = paths(*inputs[:2], fix, gain)
            for label, mask in [('turn', p[0] >= 8), ('small', p[0] < 8)]:
                if mask.any():
                    print(name, label, 'blocks / RMS m deg (1, k)', mask.sum(),
                          *(round(float(rms(x[mask])), 4) for x in p[1:]),
                          'endpoints improved', np.count_nonzero(p[3, mask] < p[1, mask]))

    report('test', np.hstack(validation), gain)
    common = np.hstack(paired)
    for i, shift in enumerate(shifts):
        compare(f'test/shift{shift}', common[:, abs(common[1]) >= 8], gain, 7+i)


if __name__ == '__main__':
    main()
