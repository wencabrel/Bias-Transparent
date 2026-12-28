#!/usr/bin/env python3
"""Pre-registered expectations for the controls rerun (reps 701-703; spec: parts A, B, C).
Written BEFORE any rep-70x run. Pass rule (same as the reps 601-603 rerun): a cell passes if its new
mean (A, B: 3 reps; C: the single rep, or the rep-702 repeat) lies in [prior min - m, prior max + m],
m = max(0.5 * (prior max - prior min), 0.02 m). Priors are every earlier completed run of the same
variant and sequence (A, B: results/summaries/eval_traj_prism_rpepos.csv; C: eval_garlileo.csv).
A miss is a finding; nothing is tuned afterwards. Writes results/summaries/expected_controls_701_703.md."""
import csv, statistics as st
from collections import defaultdict
from pathlib import Path

D = Path(__file__).resolve().parent.parent / 'results' / 'summaries'
BOXI = ['Airfield1', 'Airfield2', 'BikeTunnel1', 'BikeTunnel2', 'Park1', 'Park2']
GAR = ['Downstair', 'CorriLoop', 'BiCorridor', 'SlopeStair', 'Tunnel', 'Overpass', 'Quad']
A_VARS = ['PROXOBSGWF', 'PROXOBSEGWF_DOWN', 'PROXOBSEGWR', 'PROXOBSEWF', 'PROXOBSEGWF_NOGAIN']
B_VARS = ['P2RAW300', 'P2RAW1000', 'P2RAW3000', 'P2COR300', 'P2COR1000', 'P2COR3000']
KAPPAS = [1, 3, 10, 30, 100]

def load(path):
    d = defaultdict(list)
    for r in csv.DictReader(open(path)):
        if r['ate_rmse'] not in ('', 'nan'):
            d[(r['variant'], r['sequence'])].append(float(r['ate_rmse']))
    return d
boxi = load(D / 'eval_traj_prism_rpepos.csv'); gar = load(D / 'eval_garlileo.csv')
new = defaultdict(list)
for r in csv.DictReader(open(D / 'rerun_601_603_runs.csv')):
    if r['ate_m']:
        new[(r['variant'], r['sequence'])].append(float(r['ate_m']))

def band(a):
    if not a: return None
    lo, hi = min(a), max(a); m = max(0.5 * (hi - lo), 0.02)
    return lo - m, hi + m

def cell(prior, key):
    a = prior.get(key, [])
    b = band(a)
    return (f'{len(a)} | {min(a):.3f}-{max(a):.3f} | {b[0]:.3f}-{b[1]:.3f}' if b else '0 | none | UNKNOWN - no prior, cannot be judged')

out = ['# Expected results: controls rerun, reps 701-703 (written before any run)', '',
       'Build: repo 05f0845 code (run_seq.sh and flags unchanged since), submodule 062ea0b, binary built 2026-12-25 19:05. '
       'Strictly one run at a time, nothing else on the machine. New reps only; no run is overwritten.', '',
       '**Pass rule.** New mean within [prior min - m, prior max + m], m = max(0.5 x prior range, 0.02 m). '
       'A miss is a finding, never tuned away. A prior of "stalled" is expected to stall again.', '',
       'Columns: prior n | prior min-max (m) | expected band for the new mean (m).', '',
       'Reason for each band: the variant has run on this sequence before with the same flags; a rerun of the same '
       'code should land in the prior spread, widened for the run-to-run noise seen in reps 601-603 '
       '(single-rep outliers such as Ours-W Airfield2 0.526 against about 0.17-0.19).', '',
       '## A. Controls (6 TRaIL-Odom sequences, 3 reps each = 90 runs)', '',
       'Compare with Ours-F reps 601-603 (PROXOBSEGWF_KG, in rerun_601_603_summary.csv). Note the priors for the A variants '
       'come from the earlier campaign (no knot guard; mixed commits), so a miss here may also reflect that difference.', '']
for v in A_VARS:
    out += [f'### {v}', '', '| Sequence | prior n | prior min-max | expected band |', '|---|---|---|---|']
    out += [f'| {s} | ' + cell(boxi, (v, s)) + ' |' for s in BOXI] + ['']
out += ['## B. Gain sweep (6 TRaIL-Odom sequences, 3 reps each = 108 runs)', '',
        'Priors include the earlier sweep runs, several of which overlapped in time (see the ablation-overlap check).', '']
for v in B_VARS:
    out += [f'### {v}', '', '| Sequence | prior n | prior min-max | expected band |', '|---|---|---|---|']
    out += [f'| {s} | ' + cell(boxi, (v, s)) + ' |' for s in BOXI] + ['']
out += ['## C. Injected bias (7 GaRLILEO sequences, 84 runs)', '',
        'P3BASE and P3BIAS at kappa 1, 3, 10, 30, 100, rep 701; P3BASE1 and P3BASE100 also rep 702 (null control: '
        'rep 702 must fall in the same band as rep 701; a null-control miss means run-to-run noise exceeds the effect).', '',
        'Band per cell uses the prior reps of the same variant and sequence. Qualitative expectation (from the pass-through '
        'law, Prop. 1): P3BIAS - P3BASE grows with kappa and saturates; both are summarised by median and mean over the '
        '7 sequences with s fitted to the medians, reported as computed, not adjusted.', '']
for k in KAPPAS:
    for p in ('P3BASE', 'P3BIAS'):
        v = f'{p}{k}'
        out += [f'### {v}', '', '| Sequence | prior n | prior min-max | expected band |', '|---|---|---|---|']
        out += [f'| {s} | ' + cell(gar, (v, s)) + ' |' for s in GAR] + ['']
out += ['## Reference: Ours-F reps 601-603 (PROXOBSEGWF_KG) mean per Boxi sequence', '', '| Sequence | mean (m) |', '|---|---|']
out += [f'| {s} | {st.mean(new[("PROXOBSEGWF_KG", s)]):.3f} |' for s in BOXI] + ['']
(D / 'expected_controls_701_703.md').write_text('\n'.join(out))
print(len(out), 'lines')
