#!/usr/bin/env python
"""Summarise monitor + planner logs written by run_demo.sh (RA-L 2019 kino_replan benchmark)."""
import glob, json, os, re, sys
out = sys.argv[1]
num = r'([-+0-9.eE]+)'
rows = []
for mon in sorted(glob.glob(os.path.join(out, '*.monitor.log'))):
    tag = os.path.basename(mon).replace('.monitor.log', '')
    res = tag.split('_')[1].replace('res', '')
    trial = None
    for line in open(mon):
        if line.startswith('[trial] '): trial = json.loads(line[8:])
    if trial is None: trial = {'label': tag, 'status': 'no_result'}
    log = open(os.path.join(out, tag + '.launch.log')).read()
    kt = re.findall(r'\[kino replan\]: time: ' + num + r', search: ' + num + r', optimize: ' + num + r', adjust time:' + num, log)
    trial['plans'] = len(kt)
    if kt:
        for i, k in enumerate(['total', 'search', 'opt', 'adjust']):
            trial[k + '_ms'] = round(1e3 * sum(float(x[i]) for x in kt) / len(kt), 3)
        trial['search_ms_max'] = round(1e3 * max(float(x[1]) for x in kt), 2)
    ok1 = log.count('kinodynamic search success'); ok2 = log.count('retry search success'); fail = log.count("Can't find path")
    trial['search_first_ok'] = ok1; trial['search_retry_ok'] = ok2; trial['search_fail'] = fail
    ratios = [float(x) for x in re.findall(r'Reallocate ratio: ' + num, log)]
    trial['realloc_ratio_mean'] = round(sum(ratios) / len(ratios), 3) if ratios else None
    trial['emergency_stops'] = log.count('emergency stop')
    rows.append((res, trial))
print('[demo] ===== per-trial results =====')
for r, t in rows: print('[demo] res=%s %s' % (r, json.dumps(t, sort_keys=True)))
print('[demo] ===== summary per search resolution (mean over trials; flight stats over reached trials) =====')
def mean(k, xs):
    v = [x[k] for x in xs if x.get(k) is not None]
    return round(sum(v) / float(len(v)), 3) if v else None
first = None
groups = {}
for r in sorted(set(r for r, _ in rows), key=float):
    ts = [t for rr, t in rows if rr == r]
    ok = [t for t in ts if t.get('status') == 'reached']
    col = [t for t in ts if t.get('status') == 'collision']
    nsearch = sum(t['search_first_ok'] + t['search_retry_ok'] + t['search_fail'] for t in ts)
    nfail = sum(t['search_fail'] for t in ts)
    print('[demo] res %-4s reached %d/%d (collision %d, timeout/other %d)  flight_time %s s  length %s m  min_clear %s m  max_speed %s m/s' % (
        r, len(ok), len(ts), len(col), len(ts) - len(ok) - len(col), mean('flight_time_s', ok), mean('path_length_m', ok),
        mean('min_clearance_m', ts), mean('max_speed_mps', ok)))
    print('[demo] res %-4s planning total %s ms (search %s [max %s], B-spline opt %s, time adjust %s), plans/trial %s, search success %d/%d, realloc ratio %s' % (
        r, mean('total_ms', ts), mean('search_ms', ts), max([t.get('search_ms_max') or 0 for t in ts]), mean('opt_ms', ts), mean('adjust_ms', ts),
        mean('plans', ts), nsearch - nfail, nsearch, mean('realloc_ratio_mean', ts)))
    print('[demo] res %-4s commanded int|a|^2 %s m2/s3, int|jerk|^2 %s m2/s5, max per-axis cmd vel %s m/s, acc %s m/s2' % (
        r, mean('ctrl_cost_acc2', ok), mean('jerk2_integral', ok), max([t.get('cmd_max_axis_vel') or 0 for t in ok] or [0]),
        max([t.get('cmd_max_axis_acc') or 0 for t in ok] or [0])))
    groups[r] = (r, len(ok), len(ts), all(t['plans'] > 0 for t in ts))
    if first is None: first = groups[r]
# PASS is judged on the upstream default resolution 0.1 m if it was run, else on the finest one
r, nok, n, planned = groups.get('0.1', first)
passed = planned and n > 0 and nok >= 0.8 * n
print('[demo] RESULT: %s (kino_replan res %s reached the goal collision-free in %d/%d flights, need >= 80%%)' % (
    'PASS' if passed else 'FAIL', r, nok, n))
sys.exit(0 if passed else 1)
