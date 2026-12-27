"""Offline metrics. All windows use simulation seconds."""
from bisect import bisect_right
import json
import math


def fire(trigger, x, confirmed):
    return (trigger == 'x12' and x >= 12) or (trigger == 'adopted_successor' and confirmed)


def matched(preview, adopted, received, now, endpoint, goal):
    # A confirmed preview can postdate controller admission by several seconds.
    return (preview is not None and adopted is not None and preview <= received <= now
            and preview <= adopted <= now and math.dist(endpoint, goal) < 2)


def samples(path):
    with path.open() as stream:
        for line in stream:
            if line.endswith('\n'):
                yield json.loads(line)


def footprint(x, y, yaw, pad=.05):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+a*c-b*s, y+a*s+b*c) for a, b in
            ((-.12-pad, -.38-pad), (1.05+pad, -.38-pad),
             (1.05+pad, .38+pad), (-.12-pad, .38+pad))]


def envelope(x, y, yaw):
    # Chassis and wheels, bounding every steering angle through 30 degrees.
    # The front contact geometry can extend beyond the padded Nav2 footprint.
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+a*c-b*s, y+a*s+b*c) for a,b in
            ((-.24,-.565),(1.194,-.565),(1.194,.565),(-.24,.565))]


def active(c, t, changed):
    if c.get('trigger') == 'wp2':
        return c['edges'] + c['boxes'] + ([c['barrier']] if changed is not None and t >= changed else [])
    return c['edges'] + (c['boxes'] if (
        (c.get('trigger') == 'x12') == (changed is not None and t >= changed)) else [])


def stops(truth):
    intervals = []
    start = prev = None
    for t, x, y, a, v in truth:
        if start is not None and (abs(v) >= .05 or t-prev > .25):
            if prev-start >= .5:
                intervals.append((start, prev))
            start = None
        if abs(v) < .05 and start is None:
            start = t
        prev = t
    if start is not None and prev-start >= .5:
        intervals.append((start, prev))
    return intervals


def classify(c, valid, changed, hit, blocked, still, credits, skipped, uturn, pauses):
    if hit:
        return 'fallo de navegación'
    if not valid:
        return 'instrumentación'
    if c.get('trigger') and changed is None:
        return 'inconcluso'
    if c.get('corner'):
        if uturn or (c['boxes'] and 2 in credits) or (not c['boxes'] and skipped):
            return 'fallo de navegación'
        if 3 in credits:
            expected = [1,3] if c['boxes'] else [1,2,3]
            return 'éxito' if credits[:len(expected)] == expected and skipped == (
                [2] if c['boxes'] else []) else 'inconcluso'
        return 'fallo de navegación' if blocked else 'inconcluso'
    if c['id'] == 'cierre':
        if c['finish'] in credits or uturn:
            return 'fallo de navegación'
        return 'éxito' if blocked and still else 'inconcluso'
    if uturn or (c['id'] == 'libre' and pauses) or (c['id'].startswith('polo') and 2 in skipped):
        return 'fallo de navegación'
    if c['finish'] in credits and (2 in credits or (2 in skipped and not c['id'].startswith('polo'))):
        return 'éxito'
    return 'fallo de navegación' if blocked else 'inconcluso'


def first_return(c, poses, scans, changed):
    """First sampled scan with three returns supported by a fixture, not a planner event."""
    if not c['boxes']:
        return None
    times = [p[0] for p in poses]
    for receipt, stamp, frame, hits in scans:
        if not hits or frame != 'base_footprint':
            continue
        j = bisect_right(times, stamp)-1
        if j < 0 or stamp-times[j] > .1:
            continue
        if not active(c, stamp, changed)[len(c['edges']):]:
            continue
        _, x, y, yaw, _ = poses[j]
        nearby = [(a,b,l/2+.12,w/2+.12) for a,b,l,w in c['boxes']
                  if abs(x-a)<21+l/2 and abs(y-b)<21+w/2]
        if not nearby:
            continue
        count = 0
        for angle, distance in hits:
            px = x+distance*math.cos(yaw+angle)
            py = y+distance*math.sin(yaw+angle)
            if any(abs(px-a)<=l and abs(py-b)<=w for a,b,l,w in nearby):
                count += 1
                if count >= 3:
                    return receipt
    return None


def bypass_timing(events, index=2):
    """Keep the occupied-to-skipped interval distinct from physical stops."""
    occupied = None
    for _, code, detail, stamp in events:
        if detail.get('input_index') != str(index):
            continue
        if code == 'ROUTE_CHECKPOINT_OCCUPIED' and occupied is None:
            occupied = stamp
        elif code == 'ROUTE_CHECKPOINT_SKIPPED' and occupied is not None:
            return stamp-occupied if stamp >= occupied else None
    return None


def narrow_stop(events, truth, pauses, credits, skipped, entrance):
    """Independent stop check. Never turn a failed crossing into a pass."""
    if credits != [1] or skipped or not pauses or pauses[-1][1] != truth[-1][0]:
        return False
    requested = next((t for t, code, details, _ in events
                      if code == 'ROUTE_BLOCKED_NEEDS_OPERATOR'
                      and details.get('reason') == 'candidate_invalid:clearance_degraded'), None)
    if requested is None or truth[-1][0] - max(requested, pauses[-1][0]) < 5:
        return False
    if any(code == 'WAYPOINT_BYPASS_PREVIEW_STARTED' and d.get('input_index') == '1'
           for _, code, d, _ in events):
        return False
    return all(max(px for px, _ in envelope(x, y, yaw)) < entrance for _, x, y, yaw, _ in truth)


def analyze(c, rows):
    from shapely.geometry import Polygon, box
    def series(k):
        return [(t, *v) for t, w, name, *v in rows if name == k]
    truth = [(s, x, y, a, v) for t, x, y, a, v, s in series('truth')]
    detection = first_return(c, truth, series('scan'), next((r[0] for r in series('trigger')), None))
    events = series('event')
    def indices(code):
        return [int(d['input_index']) for t, k, d, s in events if k == 'ROUTE_CHECKPOINT_'+code]
    credits, skipped = indices('REACHED'), indices('SKIPPED')
    changed = next((r[0] for r in series('trigger')), None)
    blocked = [t for t,k,d,s in events if k in ('ROUTE_BLOCKED_WAITING','ROUTE_BLOCKED_NEEDS_OPERATOR')]
    truth = truth[next((i for i,p in enumerate(truth) if abs(p[4]) >= .1), len(truth)):]
    if not truth:
        return {'result':'instrumentación', 'reason':'sin avance medido'}
    solids = {tuple(b):box(b[0]-b[2]/2,b[1]-b[3]/2,b[0]+b[2]/2,b[1]+b[3]/2)
              for b in c['edges']+c['boxes']}
    gap = raw = outer = math.inf
    for t,x,y,a,v in truth:
        body = Polygon(footprint(x,y,a))
        hull = Polygon(envelope(x,y,a))
        for b in active(c,t,changed):
            if max(abs(x-b[0])-b[2]/2, abs(y-b[1])-b[3]/2) > raw+1.4:
                continue
            obj = solids[tuple(b)]
            distance = body.distance(obj)
            gap = min(gap, distance)
            outer = min(outer, hull.distance(obj))
            if distance < raw:
                raw = min(raw, Polygon(footprint(x,y,a,0)).distance(obj))
    pairs = list(zip(truth,truth[1:]))
    first, last = truth[0][0],truth[-1][0]
    pauses = stops(truth)
    still = bool(pauses and pauses[-1][1] == last and last-pauses[-1][0]>=5
                 and blocked and last-blocked[0]>=5)
    uturn = any(math.cos(p[3]) < -.7 for p in truth)
    scans = [p[1] for p in series('scan') if first<=p[1]<=last]
    wall = [w for t,w,k,*v in rows if k=='truth' and first<=t<=last]
    maxgap = max((b[0]-a[0] for a,b in pairs),default=999)
    valid = (maxgap <= .25 and events and scans and series('plan') and series('final')
             and not series('trigger_error') and math.isfinite(gap))
    extra = {}
    if c.get('reentry'):
        from reentry import summarize, verdict
        # The reference itself reverses direction. Evaluate progress by ordered visits.
        uturn = None
        extra = summarize(c, events, rows, credits, skipped, truth, pauses)
        if c.get('trigger') == 'wp2':
            # Independently require lidar evidence for the newly created wall.
            wall_case = dict(c, boxes=[c['barrier']], trigger='x12')
            extra['wall_scan'] = first_return(wall_case, truth, series('scan'), changed)
            extra['wall_created'] = changed
            extra['operator_at'] = next((t for t,k,d,s in events
                                         if k == 'ROUTE_BLOCKED_NEEDS_OPERATOR'), None)
            extra['crossed'] = any(x <= c['barrier'][0] for t,x,y,a,v in truth
                                   if changed is not None and t >= changed)
        result = verdict(c, extra, credits, valid, outer == 0, blocked, still, skipped)
    else:
        result = classify(c,valid,changed,raw==0,blocked,still,credits,skipped,uturn,pauses)
    if result=='éxito' and c['boxes'] and detection is None:
        result='inconcluso'
    if result=='éxito' and 1 not in credits:
        result='inconcluso'
    if result=='éxito' and outer == 0:
        result='fallo de navegación'
    side = [y for t,x,y,a,v in truth if 25<=x<=34]
    if result=='éxito' and c['id'].startswith(('camion','ancho')) and (not side or min(side)<=0 or abs(truth[-1][2])>1):
        result='fallo de navegación'
    for t,k,d,s in events:
        if (k == 'ROUTE_CHECKPOINT_SKIPPED' and not extra.get('transit')
                and (d.get('reason_code') != 'WAYPOINT_OCCUPIED'
                     or c['id'] in ('medio','libre','doble','estrecho'))):
            result='fallo de navegación'
    if c.get('corner') and c['boxes'] and result == 'éxito':
        confirmation = [t for t,k,d,s in events if k == 'ROUTE_CHECKPOINT_OCCUPIED'
                        and d.get('input_index') == '2']
        omission = [t for t,k,d,s in events if k == 'ROUTE_CHECKPOINT_SKIPPED']
        if not confirmation or confirmation[0] > omission[0]:
            result = 'inconcluso'
    if any(source==2 for t,v,b,source in series('final')):
        result='fallo de navegación'
    def switches(values, deadband):
        signs=[v>0 for v in values if abs(v)>deadband]
        return sum(x!=y for x,y in zip(signs,signs[1:]))
    lateral=[y for t,x,y,a,v in truth if 12<x<45]
    steer=[r[2] for r in series('drive') if first<r[0]<last]
    restart=[next((t for t,x,y,a,v in truth if t>b and v>=.1),None) for _,b in pauses]
    scan_ages=[t-stamp for t,stamp,*_ in series('scan') if first<=t<=last]
    costs=[age for t,reason,age in series('health') if first<=t<=last and age is not None]
    rejoin=None
    if c['boxes']:
        end=max(x+l/2 for x,y,l,w in c['boxes'])
        crossed=next((t for t,x,y,a,v in truth if x>end),None)
        if crossed is not None:
            rejoin=next((t-crossed for t,x,y,a,v in truth if t>=crossed and abs(y)<.5),None)
    if c.get('corner') and c['boxes']:
        # Project onto the departure leg instead of the entrance axis.
        (x0,y0),(x1,y1) = c['route'][2:4]
        end = max(y+w/2 for x,y,l,w in c['boxes'])
        times = [(t,abs(x-x0-(y-y0)*(x1-x0)/(y1-y0))) for t,x,y,a,v in truth if y>end]
        rejoin = next((t-times[0][0] for t,error in times if error<.5),None)
    def arrival(index):
        return next((s for t,k,d,s in events if k=='ROUTE_CHECKPOINT_REACHED'
                     and d.get('input_index')==str(index)),None)
    t1,t3=arrival(1),arrival(3)
    if c.get('reentry'):
        t1, t3 = arrival(1), arrival(5)
        lateral, rejoin = [], None
    control = {}
    if c['id'] == 'estrecho' and valid and detection is not None and outer > 0 and not uturn:
        entrance = min(x-length/2 for x, _, length, _ in c['boxes'])
        control['stop_before_passage'] = narrow_stop(events, truth, pauses, credits, skipped, entrance)
    return dict(**control, reentry=extra, result=result, first_supported_scan=detection,
                occupied_to_skipped_s=bypass_timing(events, c.get('occupied_index', 2)),
                leg_s=t3-t1 if t1 is not None and t3 is not None else None,
                steering_reversals=switches(steer,3) if steer else None,
                centerline_crossings=None if extra else switches(lateral,.5), restart=restart, rejoin_s=rejoin,
                max_scan_age=max(scan_ages,default=None),max_costmap_age=max(costs,default=None),
                wall_s=wall[-1]-wall[0] if wall else None,credits=credits, skipped=skipped, trigger=changed, blocked=blocked,
                start=first, duration=last-first, distance=sum(math.dist(a[1:3],b[1:3]) for a,b in pairs),
                rtf=(last-first)/(wall[-1]-wall[0]) if len(wall)>1 and wall[-1]>wall[0] else None,
                envelope_gap=outer if math.isfinite(outer) else None,
                gap=gap if math.isfinite(gap) else None, bare_gap=raw if math.isfinite(raw) else None,
                pauses=pauses, uturn=uturn, truth_gap=maxgap,
                scan_gap=max((b-a for a,b in zip(scans,scans[1:])),default=None))
