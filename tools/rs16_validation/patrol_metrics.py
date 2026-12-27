"""Paired scans, geometric repeatability and capture coverage. No ROS graph."""
import json
import sys
from collections import Counter

import numpy as np

ANGLES = np.arange(360)*.00872665-1.5707963
UNIT = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))
ZONES = (('front', 2.1, 1.2, 1), ('footprint', 1.05, .38, 3),
         ('approach', 2.05, .68, 3), ('inner', 3.50, .98, 3), ('outer', 5.35, 1.18, 3))


def percentiles(x):
    if not len(x):
        return []
    return np.round(np.percentile(x, [50, 95, 99, 100]), 4).tolist()


def poses(data):
    # Only the analysis uses interpolation from both sides of a scan.
    # Motion compensation was already evaluated in bag receive order.
    t, tf = data['time'], data['tf']
    tf = tf[np.argsort(tf[:, 0], kind='stable')]
    p = np.column_stack([np.interp(t, tf[:, 0], v)
                         for v in (tf[:, 1], tf[:, 2], np.unwrap(tf[:, 3]))])
    j = np.searchsorted(tf[:, 0], t)
    use = (j > 0) & (j < len(tf))
    use[use] &= np.diff(tf[:, 0])[j[use]-1] <= 150e6
    return p, use


def world(r, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return (UNIT*r[:, None]) @ np.array([[c, s], [-s, c]])+pose[:2]


def minimum(x, y):
    if len(y) == 0:
        return np.full(len(x), np.inf)
    # Two coordinate arrays, avoiding an n*m*2 tensor.
    return np.sqrt(np.min((x[:, 0, None]-y[:, 0])**2 +
                          (x[:, 1, None]-y[:, 1])**2, axis=1))


def repeatability(data, p, valid, yaw):
    """Compare only shared sectors within 50 cm, with the same two neighboring sweeps."""
    t = data['time']
    base, new = data['legacy'], data['enhanced']
    pair = (base < 15) & (new < 15)
    pair[pair] &= np.abs(base[pair] - new[pair]) <= .5
    result = {}
    # Each profile uses its own neighboring returns in odom. No ground truth.
    for k in ['legacy', 'enhanced']:
        scans = data[k]
        points = [world(np.where(r < 15, r, np.nan), pos) for r, pos in zip(scans, p)]
        by = {label: [] for label in ('all', 'turn', 'straight')}
        for i in range(1, len(t)-1):
            delta = np.diff(t[i-1:i+2])
            if (not valid[i-1:i+2].all() or np.any(delta < 70e6) or np.any(delta > 130e6)
                    or not pair[i].any()):
                continue
            prev, following = [points[j][pair[j]] for j in (i-1, i+1)]
            if not len(prev) or not len(following):
                continue
            now = points[i][pair[i]]
            residual = np.minimum(minimum(now, prev), minimum(now, following))
            by['all'].append(residual)
            if abs(yaw[i]) >= 10:
                by['turn'].append(residual)
            if abs(yaw[i]) <= 3:
                by['straight'].append(residual)
        result[k] = {}
        for label, sets in by.items():
            if sets:
                values = np.concatenate(sets)
                result[k][label] = dict(scans=len(sets), samples=len(values),
                                         cm=percentiles(100*values),
                                         beyond15=int(np.sum(values > .15)))
    return result


def intervals(mask, time):
    ids = np.flatnonzero(mask)
    if not len(ids):
        return []
    split = (np.diff(ids) != 1) | (np.diff(time[ids]) > 150e6)
    return [[round((time[g[0]]-time[0])*1e-9, 3), len(g)]
            for g in np.split(ids, np.flatnonzero(split)+1)]


def summarize(d):
    t, od = d['time'], d['odom']
    speed = np.interp(t, od[:, 0], od[:, 1])
    yaw = np.degrees(np.interp(t, od[:, 0], od[:, 2]))
    p, valid = poses(d)
    report = {'unique': len(np.unique(t)), 'tf_valid': int(valid.sum()),
              'duration': (t[-1]-t[0])*1e-9, 'dt_ms': percentiles(np.diff(t)*1e-6),
              'gaps_150ms': int(np.sum(np.diff(t)>150e6)), 'motion': Counter(d['status']),
              'turns': int((np.abs(yaw) >= 10).sum()), 'abs_yaw_deg_s': percentiles(abs(yaw)),
              'distance_m': float(np.sum(np.diff(od[:, 0])*1e-9*np.abs(od[:-1, 1]))),
              'speed_m_s': percentiles(speed), 'ring_added': int(d['restored'].sum()),
              'ring_frames': int(np.count_nonzero(d['restored']))}
    for k in ('input', 'raw', 'field'):
        rec = d[k+'_recv']
        ok = rec > 0
        report[k+'_age'] = [int(ok.sum()), percentiles((rec[ok]-t[ok])*1e-6)]
    for k in ('legacy', 'enhanced'):
        report[k+'_cpu'] = percentiles(d[k+'_ms'])
    for a, b in [('field', 'enhanced'), ('raw', 'projected'), ('field', 'legacy'),
                 ('legacy', 'enhanced')]:
        x, y = d[a], d[b]
        use = np.isfinite(x) | np.isfinite(y)
        use[np.isnan(x) | np.isnan(y)] = False
        match = np.isclose(x, y, atol=.001, rtol=0)
        report[a+'_'+b] = dict(finite_union=int(use.sum()), matched=int((match & use).sum()),
                               identical_scans=int(match.all(axis=1).sum()),
                               unmatched_presence=int(((np.isfinite(x) != np.isfinite(y)) & use).sum()))
    masks = {}
    for k in ('legacy', 'enhanced', 'field'):
        r = d[k]
        x, y = r*UNIT[:, 0], r*UNIT[:, 1]
        masks[k] = {}
        for label, length, width, threshold in ZONES:
            masks[k][label] = np.sum((x>0) & (x<length) & (abs(y)<width), axis=1) >= threshold
            report[k+'_'+label] = intervals(masks[k][label], t)
    report['zone_counts'] = {name: [int(masks[k][name].sum()) for k in masks] +
        [int((masks['legacy'][name] ^ masks['enhanced'][name]).sum())]
        for name, *_ in ZONES}
    report['consistency'] = repeatability(d, p, valid, yaw)
    return report


if __name__ == '__main__':
    print(json.dumps(summarize(dict(np.load(sys.argv[1]))), indent=2))
