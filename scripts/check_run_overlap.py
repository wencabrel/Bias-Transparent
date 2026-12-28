#!/usr/bin/env python3
"""Prove from run.json start/end times that no two runs of a given rep range overlap.
Usage: python3 scripts/check_run_overlap.py 701 703 > results/summaries/controls_701_703_overlap.txt"""
import datetime as dt, glob, json, sys
lo, hi = int(sys.argv[1]), int(sys.argv[2])
rows = []
for f in glob.glob('results/**/run.json', recursive=True):
    p = f.split('/'); rep = int(p[-2][3:]) if p[-2].startswith('rep') and p[-2][3:].isdigit() else -1
    if lo <= rep <= hi:
        j = json.load(open(f)); rows.append((dt.datetime.fromisoformat(j['start_time']), dt.datetime.fromisoformat(j['end_time']), p[-4], p[-3], p[-2], j['exit_code']))
rows.sort()
gaps = [(b[0] - a[1]).total_seconds() for a, b in zip(rows, rows[1:])]
print(f'runs: {len(rows)} (reps {lo}-{hi})'); print(f'first start: {rows[0][0]}'); print(f'last end:    {max(r[1] for r in rows)}')
print(f'consecutive pairs where the next run starts before the previous ends: {sum(g < 0 for g in gaps)}')
print(f'min gap {min(gaps):.0f} s, max gap {max(gaps):.0f} s (times are recorded to the second; 0 s = back to back)')
print(f'runs with non-zero exit code: {[(r[2], r[3], r[4]) for r in rows if r[5] != 0]}')
