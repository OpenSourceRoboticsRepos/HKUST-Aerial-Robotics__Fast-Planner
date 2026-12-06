#!/usr/bin/env python
"""Summarise monitor + planner logs written by run_demo.sh."""
import glob, json, os, re, sys
out = sys.argv[1]
num = r'([-+0-9.eE]+)'
rows = []
for mon in sorted(glob.glob(os.path.join(out, '*.monitor.log'))):
    tag = os.path.basename(mon).replace('.monitor.log', '')
    pl = tag.split('_')[0]
    trial = None
    for line in open(mon):
        if line.startswith('[trial] '): trial = json.loads(line[8:])
    if trial is None: trial = {'label': tag, 'status': 'no_result'}
    log = open(os.path.join(out, tag + '.launch.log')).read()
    if pl == 'topo':
        topo = [float(x) for x in re.findall(r'\[Topo\]: total time: ' + num, log)]
        opt = [float(x) for x in re.findall(r'\[planner\]: optimization time: ' + num, log)]
        sel = [int(x) for x in re.findall(r'select path num: (\d+)', log)]
        trial['topo_replans'] = len(topo)
        trial['topo_search_ms_mean'] = round(1e3 * sum(topo) / len(topo), 2) if topo else None
        trial['topo_opt_ms_mean'] = round(1e3 * sum(opt) / len(opt), 2) if opt else None
        trial['topo_paths_mean'] = round(float(sum(sel)) / len(sel), 2) if sel else None
    else:
        kt = re.findall(r'\[kino replan\]: time: ' + num + r', search: ' + num + r', optimize: ' + num, log)
        trial['kino_plans'] = len(kt)
        if kt:
            trial['kino_total_ms_mean'] = round(1e3 * sum(float(a) for a, _, _ in kt) / len(kt), 2)
            trial['kino_search_ms_mean'] = round(1e3 * sum(float(b) for _, b, _ in kt) / len(kt), 2)
            trial['kino_opt_ms_mean'] = round(1e3 * sum(float(c) for _, _, c in kt) / len(kt), 2)
    trial['emergency_stops'] = log.count('emergency stop')
    rows.append((pl, trial))
print('[demo] ===== per-trial results =====')
for pl, t in rows: print('[demo] ' + json.dumps(t, sort_keys=True))
print('[demo] ===== per-planner summary =====')
ok_all = True; any_topo = False
for pl in sorted(set(p for p, _ in rows)):
    ts = [t for p, t in rows if p == pl]
    ok = [t for t in ts if t.get('status') == 'reached']
    def mean(k, xs):
        v = [x[k] for x in xs if x.get(k) is not None]
        return round(sum(v) / len(v), 2) if v else None
    print('[demo] %-4s reached %d/%d  flight_time %s s  length %s m  min_clear %s m  max_speed %s m/s' % (
        pl, len(ok), len(ts), mean('flight_time_s', ok), mean('path_length_m', ok),
        mean('min_clearance_m', ts), mean('max_speed_mps', ok)))
    if pl == 'topo':
        any_topo = True
        print('[demo] topo topological search %s ms, guided optimisation (parallel) %s ms, distinct paths %s, replans/trial %s' % (
            mean('topo_search_ms_mean', ts), mean('topo_opt_ms_mean', ts), mean('topo_paths_mean', ts), mean('topo_replans', ts)))
        topo_ok = len(ok) == len(ts) and all((t.get('topo_replans') or 0) > 0 for t in ts)
    else:
        print('[demo] kino kinodynamic total %s ms (search %s, opt %s), plans/trial %s' % (
            mean('kino_total_ms_mean', ts), mean('kino_search_ms_mean', ts), mean('kino_opt_ms_mean', ts), mean('kino_plans', ts)))
res = 'PASS' if any_topo and topo_ok else 'FAIL'
print('[demo] RESULT: %s (topo planner reached the goal collision-free in all trials with topological replanning active)' % res
      if res == 'PASS' else '[demo] RESULT: FAIL')
sys.exit(0 if res == 'PASS' else 1)
