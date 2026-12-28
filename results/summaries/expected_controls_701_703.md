# Expected results: controls rerun, reps 701-703 (written before any run)

Build: repo 05f0845 code (run_seq.sh and flags unchanged since), submodule 062ea0b, binary built 2026-12-25 19:05. Strictly one run at a time, nothing else on the machine. New reps only; no run is overwritten.

**Pass rule.** New mean within [prior min - m, prior max + m], m = max(0.5 x prior range, 0.02 m). A miss is a finding, never tuned away. A prior of "stalled" is expected to stall again.

Columns: prior n | prior min-max (m) | expected band for the new mean (m).

Reason for each band: the variant has run on this sequence before with the same flags; a rerun of the same code should land in the prior spread, widened for the run-to-run noise seen in reps 601-603 (single-rep outliers such as Ours-W Airfield2 0.526 against about 0.17-0.19).

## A. Controls (6 TRaIL-Odom sequences, 3 reps each = 90 runs)

Compare with Ours-F reps 601-603 (PROXOBSEGWF_KG, in rerun_601_603_summary.csv). Note the priors for the A variants come from the earlier campaign (no knot guard; mixed commits), so a miss here may also reflect that difference.

### PROXOBSGWF

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 3 | 0.359-0.409 | 0.335-0.434 |
| Airfield2 | 3 | 0.146-0.166 | 0.126-0.186 |
| BikeTunnel1 | 3 | 1.039-1.086 | 1.016-1.109 |
| BikeTunnel2 | 3 | 0.599-0.630 | 0.579-0.650 |
| Park1 | 3 | 0.607-0.864 | 0.479-0.992 |
| Park2 | 3 | 1.336-1.429 | 1.290-1.475 |

### PROXOBSEGWF_DOWN

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 3 | 0.260-0.290 | 0.240-0.310 |
| Airfield2 | 3 | 0.150-0.174 | 0.130-0.194 |
| BikeTunnel1 | 3 | 1.092-1.398 | 0.939-1.551 |
| BikeTunnel2 | 3 | 0.651-0.699 | 0.628-0.722 |
| Park1 | 3 | 0.538-0.899 | 0.358-1.080 |
| Park2 | 3 | 1.173-1.688 | 0.916-1.946 |

### PROXOBSEGWR

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 3 | 13.308-26.480 | 6.723-33.065 |
| Airfield2 | 3 | 1.513-1.661 | 1.439-1.736 |
| BikeTunnel1 | 3 | 48.192-76.207 | 34.185-90.215 |
| BikeTunnel2 | 3 | 51.200-81.904 | 35.848-97.255 |
| Park1 | 3 | 18.646-20.882 | 17.528-22.000 |
| Park2 | 3 | 16.679-29.705 | 10.165-36.218 |

### PROXOBSEWF

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 3 | 0.080-0.085 | 0.060-0.105 |
| Airfield2 | 3 | 0.172-0.180 | 0.152-0.200 |
| BikeTunnel1 | 3 | 1.366-1.742 | 1.179-1.930 |
| BikeTunnel2 | 3 | 0.429-0.604 | 0.342-0.691 |
| Park1 | 3 | 0.179-0.437 | 0.050-0.567 |
| Park2 | 3 | 0.474-0.776 | 0.323-0.926 |

### PROXOBSEGWF_NOGAIN

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 3 | 0.071-0.079 | 0.051-0.099 |
| Airfield2 | 3 | 0.120-0.124 | 0.100-0.144 |
| BikeTunnel1 | 3 | 19.629-22.561 | 18.163-24.027 |
| BikeTunnel2 | 3 | 3.210-4.470 | 2.580-5.100 |
| Park1 | 3 | 0.694-1.244 | 0.419-1.519 |
| Park2 | 3 | 0.493-1.761 | -0.140-2.394 |

## B. Gain sweep (6 TRaIL-Odom sequences, 3 reps each = 108 runs)

Priors include the earlier sweep runs, several of which overlapped in time (see the ablation-overlap check).

### P2RAW300

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 2 | 0.080-0.130 | 0.055-0.155 |
| Airfield2 | 2 | 0.179-0.201 | 0.159-0.221 |
| BikeTunnel1 | 2 | 0.925-0.977 | 0.899-1.003 |
| BikeTunnel2 | 2 | 0.291-0.329 | 0.271-0.349 |
| Park1 | 2 | 0.386-0.477 | 0.340-0.522 |
| Park2 | 2 | 0.426-1.169 | 0.054-1.541 |

### P2RAW1000

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 2 | 0.446-0.498 | 0.421-0.524 |
| Airfield2 | 2 | 0.413-0.422 | 0.393-0.442 |
| BikeTunnel1 | 2 | 1.887-1.911 | 1.867-1.931 |
| BikeTunnel2 | 2 | 0.654-0.656 | 0.634-0.676 |
| Park1 | 2 | 0.906-0.928 | 0.886-0.948 |
| Park2 | 2 | 1.177-1.618 | 0.957-1.838 |

### P2RAW3000

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 1 | 0.946-0.946 | 0.926-0.966 |
| Airfield2 | 2 | 0.476-0.520 | 0.453-0.542 |
| BikeTunnel1 | 2 | 2.471-2.511 | 2.451-2.532 |
| BikeTunnel2 | 2 | 0.775-0.780 | 0.755-0.800 |
| Park1 | 2 | 1.248-1.656 | 1.043-1.860 |
| Park2 | 2 | 1.688-1.942 | 1.562-2.068 |

### P2COR300

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 2 | 0.080-0.102 | 0.060-0.122 |
| Airfield2 | 2 | 0.206-0.217 | 0.186-0.237 |
| BikeTunnel1 | 2 | 0.766-0.836 | 0.732-0.871 |
| BikeTunnel2 | 2 | 0.142-0.231 | 0.097-0.276 |
| Park1 | 2 | 0.369-0.394 | 0.349-0.414 |
| Park2 | 2 | 0.562-0.597 | 0.542-0.617 |

### P2COR1000

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 2 | 0.094-0.107 | 0.074-0.127 |
| Airfield2 | 2 | 0.246-0.257 | 0.226-0.277 |
| BikeTunnel1 | 2 | 0.616-0.622 | 0.596-0.642 |
| BikeTunnel2 | 2 | 0.144-0.208 | 0.112-0.240 |
| Park1 | 2 | 0.344-0.365 | 0.324-0.385 |
| Park2 | 2 | 0.327-0.918 | 0.031-1.214 |

### P2COR3000

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Airfield1 | 2 | 0.096-0.097 | 0.076-0.117 |
| Airfield2 | 2 | 0.267-0.281 | 0.247-0.301 |
| BikeTunnel1 | 2 | 0.522-0.557 | 0.502-0.577 |
| BikeTunnel2 | 2 | 0.131-0.157 | 0.111-0.177 |
| Park1 | 2 | 0.177-0.418 | 0.057-0.538 |
| Park2 | 2 | 0.498-0.622 | 0.436-0.684 |

## C. Injected bias (7 GaRLILEO sequences, 84 runs)

P3BASE and P3BIAS at kappa 1, 3, 10, 30, 100, rep 701; P3BASE1 and P3BASE100 also rep 702 (null control: rep 702 must fall in the same band as rep 701; a null-control miss means run-to-run noise exceeds the effect).

Band per cell uses the prior reps of the same variant and sequence. Qualitative expectation (from the pass-through law, Prop. 1): P3BIAS - P3BASE grows with kappa and saturates; both are summarised by median and mean over the 7 sequences with s fitted to the medians, reported as computed, not adjusted.

### P3BASE1

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 2 | 0.114-0.118 | 0.094-0.138 |
| CorriLoop | 2 | 0.099-0.099 | 0.079-0.119 |
| BiCorridor | 2 | 0.570-0.609 | 0.550-0.629 |
| SlopeStair | 2 | 0.543-0.596 | 0.516-0.623 |
| Tunnel | 2 | 0.168-0.171 | 0.148-0.191 |
| Overpass | 2 | 0.230-0.297 | 0.197-0.331 |
| Quad | 2 | 0.853-0.881 | 0.833-0.901 |

### P3BIAS1

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 1 | 0.114-0.114 | 0.094-0.134 |
| CorriLoop | 1 | 0.101-0.101 | 0.081-0.121 |
| BiCorridor | 1 | 0.252-0.252 | 0.232-0.272 |
| SlopeStair | 1 | 0.642-0.642 | 0.622-0.662 |
| Tunnel | 1 | 0.189-0.189 | 0.169-0.209 |
| Overpass | 1 | 0.251-0.251 | 0.231-0.271 |
| Quad | 1 | 0.858-0.858 | 0.838-0.878 |

### P3BASE3

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 1 | 0.112-0.112 | 0.092-0.132 |
| CorriLoop | 1 | 0.092-0.092 | 0.072-0.112 |
| BiCorridor | 1 | 0.609-0.609 | 0.589-0.629 |
| SlopeStair | 1 | 0.570-0.570 | 0.550-0.590 |
| Tunnel | 1 | 0.191-0.191 | 0.171-0.211 |
| Overpass | 1 | 0.242-0.242 | 0.222-0.262 |
| Quad | 1 | 0.870-0.870 | 0.850-0.890 |

### P3BIAS3

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 1 | 0.126-0.126 | 0.106-0.146 |
| CorriLoop | 1 | 0.102-0.102 | 0.082-0.122 |
| BiCorridor | 1 | 0.309-0.309 | 0.289-0.329 |
| SlopeStair | 1 | 0.585-0.585 | 0.565-0.605 |
| Tunnel | 1 | 0.185-0.185 | 0.165-0.205 |
| Overpass | 1 | 0.214-0.214 | 0.194-0.234 |
| Quad | 1 | 0.896-0.896 | 0.876-0.916 |

### P3BASE10

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 2 | 0.113-0.141 | 0.093-0.161 |
| CorriLoop | 1 | 0.094-0.094 | 0.074-0.114 |
| BiCorridor | 1 | 0.626-0.626 | 0.606-0.646 |
| SlopeStair | 1 | 0.551-0.551 | 0.531-0.571 |
| Tunnel | 1 | 0.174-0.174 | 0.154-0.194 |
| Overpass | 1 | 0.227-0.227 | 0.207-0.247 |
| Quad | 1 | 0.900-0.900 | 0.880-0.920 |

### P3BIAS10

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 2 | 0.151-0.166 | 0.131-0.186 |
| CorriLoop | 1 | 0.105-0.105 | 0.085-0.125 |
| BiCorridor | 1 | 0.563-0.563 | 0.543-0.583 |
| SlopeStair | 1 | 0.560-0.560 | 0.540-0.580 |
| Tunnel | 1 | 0.306-0.306 | 0.286-0.326 |
| Overpass | 1 | 0.235-0.235 | 0.215-0.255 |
| Quad | 1 | 0.817-0.817 | 0.797-0.837 |

### P3BASE30

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 1 | 0.133-0.133 | 0.113-0.153 |
| CorriLoop | 1 | 0.097-0.097 | 0.077-0.117 |
| BiCorridor | 1 | 0.604-0.604 | 0.584-0.624 |
| SlopeStair | 1 | 0.575-0.575 | 0.555-0.595 |
| Tunnel | 1 | 0.204-0.204 | 0.184-0.224 |
| Overpass | 1 | 0.163-0.163 | 0.143-0.183 |
| Quad | 1 | 0.881-0.881 | 0.861-0.901 |

### P3BIAS30

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 1 | 0.208-0.208 | 0.188-0.228 |
| CorriLoop | 1 | 0.122-0.122 | 0.102-0.142 |
| BiCorridor | 1 | 0.602-0.602 | 0.582-0.622 |
| SlopeStair | 1 | 0.567-0.567 | 0.547-0.587 |
| Tunnel | 1 | 0.328-0.328 | 0.308-0.348 |
| Overpass | 1 | 0.173-0.173 | 0.153-0.193 |
| Quad | 1 | 0.803-0.803 | 0.783-0.823 |

### P3BASE100

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 2 | 0.311-0.391 | 0.272-0.431 |
| CorriLoop | 2 | 0.096-0.119 | 0.076-0.139 |
| BiCorridor | 2 | 1.109-1.623 | 0.851-1.881 |
| SlopeStair | 2 | 0.518-0.541 | 0.498-0.561 |
| Tunnel | 2 | 0.385-0.485 | 0.336-0.534 |
| Overpass | 2 | 0.251-0.821 | -0.034-1.107 |
| Quad | 2 | 0.796-0.853 | 0.768-0.881 |

### P3BIAS100

| Sequence | prior n | prior min-max | expected band |
|---|---|---|---|
| Downstair | 1 | 0.350-0.350 | 0.330-0.370 |
| CorriLoop | 1 | 0.195-0.195 | 0.175-0.215 |
| BiCorridor | 1 | 1.535-1.535 | 1.515-1.555 |
| SlopeStair | 1 | 0.577-0.577 | 0.557-0.597 |
| Tunnel | 1 | 0.844-0.844 | 0.824-0.864 |
| Overpass | 1 | 0.612-0.612 | 0.592-0.632 |
| Quad | 1 | 0.734-0.734 | 0.714-0.754 |

## Reference: Ours-F reps 601-603 (PROXOBSEGWF_KG) mean per Boxi sequence

| Sequence | mean (m) |
|---|---|
| Airfield1 | 0.092 |
| Airfield2 | 0.288 |
| BikeTunnel1 | 0.774 |
| BikeTunnel2 | 0.256 |
| Park1 | 0.351 |
| Park2 | 0.365 |
