#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Safety checks on autoland_circuit_test.py runs.

usage: check_circuit_safety.py RUNDIR [RUNDIR ...]

Per run, one line, then PASS or FAIL:
- low turn: the most the aircraft turned in one stretch below AUTOLAND_WP_ALT - 3 m.
  The circle descent turns at most about its arc (up to 320 degrees) down there; a
  lap below circuit height adds 360. FAIL above 330.
- go-around or climb-out: from 3 s after it starts until back at AUTOLAND_WP_ALT, the
  largest course difference from its line (the runway, or the course it climbed out
  on). FAIL above 25 degrees (it turned below circuit height), or if it never got
  back up.
- final: dive-to-the-glide-path messages, the final's glide, touchdown from the aim
  (the firmware's report minus AUTOLAND_TD_OFS), peak sink below 10 m.
- FAIL if it didn't land (still armed at the end).
"""
import json
import math
import re
import sys

LOW_TURN_LIMIT = 330.0
GO_AROUND_COURSE_LIMIT = 25.0


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def check(rundir):
    r = json.load(open(rundir + '/result.json'))
    opt = r['opt']
    hdg = r['home'][3]
    wpalt = float(opt.get('wpalt', 12))
    tdo = float(opt.get('tdo', 25))
    ga_hgt = max(wpalt, 10.0)
    track = [p for p in r['track'] if p['phase'] == 'autoland']
    msgs = r.get('tmsgs', [])
    fails = []

    # course over the ground where it is moving
    for p in track:
        gs = math.hypot(p['vx'], p['vy'])
        p['crs'] = math.degrees(math.atan2(p['vy'], p['vx'])) % 360 if gs > 3 else None

    # largest turn in one stretch below circuit height
    worst_low, turned, prev = 0.0, 0.0, None
    for p in track:
        if p['armed'] and p['rel'] < wpalt - 3 and p['crs'] is not None:
            if prev is not None:
                turned += abs(wrap180(p['crs'] - prev))
            prev = p['crs']
            worst_low = max(worst_low, turned)
        elif p['rel'] >= wpalt - 3:
            turned, prev = 0.0, None
    if worst_low > LOW_TURN_LIMIT:
        fails.append('turned %.0f deg below %.0fm' % (worst_low, wpalt - 3))

    # go-arounds and climb-outs: straight until back at circuit height; along the
    # runway line, or for a climb from below circuit height on the course it had
    gas = []
    for t, _, text in msgs:
        runway = 'go-around (' in text or 'high, climbing straight out' in text
        if runway or 'below circuit, climbing straight out' in text:
            seg = [p for p in track if p['t'] >= t]
            up = next((p['t'] for p in seg if p['rel'] >= ga_hgt - 1.5), None)
            end = up if up is not None else (seg[-1]['t'] if seg else t)
            ref = hdg if runway else next((p['crs'] for p in seg if p['crs'] is not None), hdg)
            dev = max([abs(wrap180(p['crs'] - ref)) for p in seg
                       if t + 3 <= p['t'] <= end and p['crs'] is not None] or [0.0])
            low = min([p['rel'] for p in seg if p['t'] <= end] or [float('nan')])
            kind = 'GA' if 'go-around' in text else 'climb-out'
            gas.append('%s at %.0fs: lowest %.1fm, course dev %.0f, %s' %
                       (kind, t, low, dev, 'back up %.0fs later' % (up - t) if up is not None else 'NEVER back up'))
            if dev > GO_AROUND_COURSE_LIMIT:
                fails.append('%s turned %.0f deg off its line' % (kind, dev))
            if up is None:
                fails.append('%s never reached %.0fm' % (kind, ga_hgt))

    texts = [m[2] for m in msgs]
    steep = [x for x in texts if 'diving' in x]
    glide = [x for x in texts if 'glide slope' in x]
    td = None
    for x in texts:
        mt = re.search(r'touchdown ([-+]?\d+)m from roll start', x)
        if mt:
            td = float(mt.group(1)) + tdo
    landed = bool(track) and not track[-1]['armed']
    if not landed:
        fails.append('did not land')

    # peak sink below 10 m on the last approach (after the last "Landing approach start")
    t_app = max([t for t, _, x in msgs if 'Landing approach start' in x] or [0])
    sink = []
    pts = [p for p in track if p['t'] >= t_app and p['armed']]
    for a, b in zip(pts, pts[1:]):
        if b['rel'] < 10 and b['t'] > a['t']:
            sink.append((a['rel'] - b['rel']) / (b['t'] - a['t']))
    peak = max(sink) if sink else float('nan')
    gspd = max([math.hypot(p['vx'], p['vy']) for p in pts if p['rel'] < 10] or [float('nan')])

    print('%s: %s' % (rundir, 'PASS' if not fails else 'FAIL: ' + '; '.join(fails)))
    print('    low turn %.0f deg | go-arounds %d | dive %s | %s' %
          (worst_low, len(gas), steep or '-', glide[-1] if glide else '-'))
    print('    touchdown from aim %s | peak sink <10m %.1f m/s | max gspd <10m %.1f m/s' %
          ('%+.0fm' % td if td is not None else 'n/a', peak, gspd))
    for g in gas:
        print('    ' + g)
    keys = ('another lap', 'go-around', 'diving', 'climbing', 'descent ', 'circle at', 'TEST:')
    for t, _, x in msgs:
        if any(k in x for k in keys):
            print('      %.0fs %s' % (t, x))
    return not fails


if __name__ == '__main__':
    ok = all([check(d) for d in sys.argv[1:]])
    sys.exit(0 if ok else 1)
