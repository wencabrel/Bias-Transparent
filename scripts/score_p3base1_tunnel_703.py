#!/usr/bin/env python3
"""Score the single rerun P3BASE1 / Tunnel / rep 703 (GaRLILEO GT as released, evo APE SE3) and set it beside
the other P3BASE1 / Tunnel runs. rep 701 failed (kept on record); rep 702 and 703 completed.
The band is the one pre-registered for P3BASE1 / Tunnel in expected_controls_701_703.md (not changed)."""
import contextlib, io, json, re, sys, tempfile
from pathlib import Path
R = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(R / 'scripts'))
import eval_traj as et
tmp = Path(tempfile.mkdtemp())
def ate(est, gt):
    with contextlib.redirect_stdout(io.StringIO()):
        et.run_evo('ape', gt, est, str(tmp / 'a.zip'), [])
        return et.read_stats(str(tmp / 'a.zip'))['rmse']
band = None; cur = None
for l in open(R / 'results/summaries/expected_controls_701_703.md'):
    if l.startswith('### '): cur = l[4:].strip()
    m = re.match(r'\| Tunnel \| (\d+) \| ([\d.]+)-([\d.]+) \| (-?[\d.]+)-([\d.]+) \|', l)
    if m and cur == 'P3BASE1': band = (float(m[4]), float(m[5]))
rows = ['rep,result,ate_m,start,end,in_band']
for rep in (701, 702, 703):
    d = R / 'results/explore_garlileo/P3BASE1/Tunnel' / f'rep{rep}'
    j = json.load(open(d / 'run.json')); est = d / 'trail_output/poses.txt'
    if not est.exists():
        rows.append(f"{rep},failed (exit {j['exit_code']}; no trajectory),,{j['start_time']},{j['end_time']},"); continue
    x = ate(est, R / 'data/GaRLILEO/GT_Trajectory/Tunnel_gt.txt')
    rows.append(f"{rep},completed,{x:.6f},{j['start_time']},{j['end_time']},{'IN' if band[0] <= x <= band[1] else 'OUT'}")
rows.append(f'# pre-registered band P3BASE1/Tunnel: {band[0]}-{band[1]}')
(R / 'results/summaries/p3base1_tunnel_701_703.csv').write_text('\n'.join(rows) + '\n')
print('\n'.join(rows))
