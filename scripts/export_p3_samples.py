#!/usr/bin/env python3
"""Export the per-sample pass-through values behind the part C medians (controls rerun, rep 701; null control
701 vs 702). Same definitions and same functions as analyze_p3.pass_through (degenerate windows of run a,
|v_a_x| > 0.3 m/s, every 5th pose, 2 s trimmed at each end), so the medians of this file equal the table in
controls_701_703_tables.md. Columns: kind (bias = P3BIAS-vs-P3BASE, null = P3BASE rep 701 vs 702), kappa,
sequence, t (s, pose clock), v_a_x, v_b_x (radar-frame forward velocity of run a and run b, m/s), omega.
Writes results/summaries/controls_701_703_p3_samples.csv."""
import csv, sys
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(R / 'scripts'))
import analyze_p3 as P3
D = P3.D

def samples(dir_a, dir_b, Rb, pb):
    if not (dir_a / 'trail_output/poses.txt').exists() or not (dir_b / 'trail_output/poses.txt').exists():
        return None
    ta, _, _ = D.load_pose_file(dir_a / 'trail_output/poses.txt')
    ts = ta[(ta > ta[0] + 2) & (ta < ta[-1] - 2)][::5]
    v_a, _ = P3.radar_fwd_vel(dir_a, Rb, pb, ts); v_b, _ = P3.radar_fwd_vel(dir_b, Rb, pb, ts)
    deg = P3.degenerate_mask(dir_a / 'scan_log.csv', ts)
    ok = deg & np.isfinite(v_a) & np.isfinite(v_b) & (np.abs(v_a) > 0.3)
    om = -(1 + P3.EPS) * (v_b[ok] - v_a[ok]) / (P3.EPS * v_a[ok])
    return ts[ok], v_a[ok], v_b[ok], om

out = R / 'results/summaries/controls_701_703_p3_samples.csv'
n = 0
with open(out, 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['kind', 'kappa', 'sequence', 't', 'v_a_x', 'v_b_x', 'omega'])
    for kind, kappas in (('bias', [1, 3, 10, 30, 100]), ('null', [1, 100])):
        for k in kappas:
            for s in P3.GARLILEO:
                Rb, pb, _ = D.load_extrinsics(s)
                a = P3.run_dir(f'P3BASE{k}', s, 701)
                b = P3.run_dir(f'P3BIAS{k}', s, 701) if kind == 'bias' else P3.run_dir(f'P3BASE{k}', s, 702)
                r = samples(a, b, Rb, pb)
                if r is None: continue
                for t, va, vb, om in zip(*r):
                    w.writerow([kind, k, s, f'{t:.3f}', f'{va:.5f}', f'{vb:.5f}', f'{om:.5f}']); n += 1
print(n, 'rows ->', out)
