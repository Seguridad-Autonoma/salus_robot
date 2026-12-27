"""Anonymous WP2 cut. Local +X south, +Y east. No map is sent to Nav2."""
import json
import math


def geometry():
    # WP76 followed by WP0..WP6. The return is artificial.
    points = [(8.73, 74.59), (9.45, 24.63), (3.25, 13.37),
              (0, 0), (10.51, -3.18), (12.60, 16.21), (12.73, 22.98),
              (11.17, 51.80), (11.11, 101.01), (8.73, 110)]
    route = [[round(74.59-y, 3), round(x-8.73, 3)] for x, y in points]
    # Low-confidence island, other trailer and remote boundaries.
    edges = [[83.59, -8.73, 4, 10], [58.59, 8.77, 12, 2.5],
             [39.59, 13, 102, .2], [39.59, -22, 102, .2], [90.59, -4.5, .2, 35]]
    return dict(route=route, edges=edges, finish=5, limit_s=210,
                labels=['WP76'] + [f'Punto {i}' for i in range(1, 9)] + ['Cierre'])


def confirmed_transit(events, rows, hit):
    """Only the WP1 approach fixtures permit this alternative to direct occupancy."""
    def one(code):
        matches = [(stamp, d) for _, k, d, stamp in events if k == code]
        return matches[0] if len(matches) == 1 else (None, {})

    abort, failure = one('GOAL_RESULT_ABORTED')
    start, request = one('WAYPOINT_BYPASS_PREVIEW_STARTED')
    release, hold = one('COLLISION_HOLD_RELEASED')
    accepted, path = one('WAYPOINT_BYPASS_PREVIEW_ACCEPTED')
    skipped, visit = one('ROUTE_CHECKPOINT_SKIPPED')
    if (None in (abort, start, release, accepted, skipped, hit)
            or not abort < start < release <= accepted < skipped or abs(hit-skipped) > .1
            or failure.get('failure_code') != 'NO_VALID_PATH' or not hold.get('waypoint_hold_id')
            or request.get('reason_code') != 'NO_VALID_PATH'
            or path.get('reason_code') != 'PERSISTENT_APPROACH_BLOCKED'
            or visit.get('reason_code') != path['reason_code']
            or path.get('path_health_reason') != 'path_healthy' or path.get('path_health_state') != '0'
            or any(d.get('input_index') != '2' or d.get('next_input_index') != '3'
                   for d in (request, path, visit))):
        return False
    maps = [r[3:] for r in rows if r[2] == 'wp1_approach' and abort < r[0] <= start]
    brakes = [r for r in rows if r[2] == 'final' and start <= r[0] < release]
    successor = next((s for _, k, d, s in events if k == 'ROUTE_CHUNK_DISPATCHED'
                      and start < s < release and json.loads(d['input_indices']) == [3]), None)
    return bool(maps and maps[-1][1] and maps[-1][0]-abort >= 1 and 0 <= start-maps[-1][0] < 1
                and brakes and all(r[3] == 0 and r[4] == 100 for r in brakes) and successor
                and any(r[2] == 'health' and r[3] == 'path_healthy' and successor <= r[0] < release
                        for r in rows))


def summarize(c, events, rows, credits, skipped, poses, pauses):
    chunks, verdicts, plans = [], [], []
    target = c['route'][4]
    loaded = {r[3] for r in rows if r[2] == 'controller_plan'}
    for t, code, d, stamp in events:
        if code == 'ROUTE_CHUNK_DISPATCHED':
            chunks.append(dict(t=stamp, indices=json.loads(d.get('input_indices', '[]')),
                               yaw=json.loads(d.get('yaws_deg', '[]'))))
    for t, wall, k, *v in rows:
        if k == 'notice' and 'SALUS_PLAN ' in v[1]:
            verdicts.append([t, v[1].split('SALUS_PLAN ')[-1]])
        if k == 'wp3':
            plans.append(dict(t=t, stamp=v[0], yaw=v[1], loaded=v[0] in loaded))
    def event(code, index):
        return next((s for _, k, d, s in events if k == 'ROUTE_CHECKPOINT_'+code
                     and d.get('input_index') == str(index)), None)
    occ, omit, hit = event('OCCUPIED', 2), event('SKIPPED', 2), event('REACHED', 3)
    reason = [d.get('reason_code') for _, k, d, _ in events if k == 'ROUTE_CHECKPOINT_SKIPPED']
    bypass = (occ is not None and omit is not None and occ <= omit and skipped == [2]
              and reason == ['WAYPOINT_OCCUPIED'] and 2 not in credits)
    transit = (c.get('reentry') in ('camion', 'retraido') and occ is None
               and skipped == [2] and 2 not in credits and confirmed_transit(events, rows, hit))
    # Replacement is sometimes announced by the preview rather than as a new chunk.
    indices = [r['indices'] for r in chunks]
    singleton = any(r[2] == 'chunk_path' and len(r[3]) == 1 and
                    math.dist(r[3][0], c['route'][3]) < 1.0 for r in rows)
    # Report angles in the original map convention, removing the +90 degree rotation.
    def field(deg):
        return (deg + 90) % 360 - 180
    for plan in plans:
        plan['map_deg'] = field(plan['yaw'])
    for chunk in chunks:
        chunk['map_deg'] = [field(yaw) for yaw in chunk['yaw']]
    at_hit = min(poses, key=lambda p: abs(p[0]-hit)) if hit is not None else None
    pose = None
    if at_hit is not None and abs(at_hit[0]-hit) <= .25:
        _, x, y, heading, speed = at_hit
        pose = [y+8.73, 74.59-x, field(math.degrees(heading)), speed]
    observed = any(r[2] == 'controller_plan' for r in rows)
    if not observed:
        for plan in plans:
            plan['loaded'] = None
    after = [v for t,v in verdicts if hit is not None and t >= hit]
    return dict(chunks=chunks, singleton=singleton, wp2_pose=pose, controller_seen=observed, plans_wp3=plans, decisions=verdicts, occupied=occ,
                skipped_at=omit, bypass=bypass, transit=transit, wp2=hit, wp3=event('REACHED', 4),
                wp4=event('REACHED', 5), approach=[1,2,3,4,5] in indices,
                resumed=[4,5,6] in indices, rejected_uturn=sum('PLANNER_U_TURN' in v for v in after),
                admitted_after=sum('event=accepted' in v for v in after),
                intervention=any(k=='ROUTE_BLOCKED_NEEDS_OPERATOR' for _,k,_,_ in events),
                stopped_s=sum(b-a for a,b in pauses),
                min_wp3_m=min(math.dist(p[1:3], target) for p in poses))


def verdict(c, info, credits, valid, overlap, blocked, still, skipped):
    if overlap:
        return 'fallo de navegación'
    if not valid:
        return 'instrumentación'
    if c['reentry'] == 'cara_cierre':
        if info['crossed'] or 5 in credits or any(i != 2 for i in skipped):
            return 'fallo de navegación'
        created = info['wall_created']
        hit = info['wp2']
        if hit is not None and (created is None or info['wall_scan'] is None):
            return 'instrumentación'
        if not info['bypass'] or hit is None or not info['skipped_at'] <= hit <= created:
            return 'inconcluso'
        extended = any(info['occupied'] <= chunk['t'] <= info['skipped_at']
                       and chunk['indices'][:3] == [3, 4, 5] for chunk in info['chunks'])
        if not extended or not info['intervention'] or info['operator_at'] < info['wall_scan']:
            return 'inconcluso'
        return 'éxito' if blocked and still else 'inconcluso'
    if c['reentry'] == 'cierre':
        if any(i >= 3 for i in credits):
            return 'fallo de navegación'
        return 'éxito' if blocked and still else 'inconcluso'
    if c['boxes']:
        if not (info['bypass'] or info.get('transit')):
            return 'fallo de navegación' if skipped else 'inconcluso'
        expected = [1, 3, 4, 5]
    else:
        if skipped:
            return 'fallo de navegación'
        expected = [1, 2, 3, 4, 5]
    if blocked or info['intervention']:
        return 'fallo de navegación'
    return 'éxito' if [i for i in credits if 1 <= i <= 5] == expected else 'inconcluso'
