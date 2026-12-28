#!/usr/bin/env bash
# Controls rerun, strictly one run at a time. Order per spec: PROXOBSGWF, PROXOBSEGWF_DOWN; then B; then C; then rest of A.
# Never overwrites: a run is skipped only if its run.json already exists.
R=/home/wen/Desktop/Radar-Lidar; cd $R
BOXI="Airfield1 Airfield2 BikeTunnel1 BikeTunnel2 Park1 Park2"
GAR="Downstair CorriLoop BiCorridor SlopeStair Tunnel Overpass Quad"
run() { # variant seq rep
  v=$1; s=$2; r=$3
  case "$s" in Downstair|CorriLoop|BiCorridor|SlopeStair|Tunnel|Overpass|Quad) d=results/explore_garlileo;; *) d=results;; esac
  if [ -f "$R/$d/$v/$s/rep$r/run.json" ]; then echo "SKIP $v $s rep$r (exists)"; return; fi
  echo "$(date -Is) RUN $v $s rep$r"; scripts/run_seq.sh $v $s $r 2>&1 | tail -1
}
boxi_group() { for v in "$@"; do :; done; for rep in 701 702 703; do for s in $BOXI; do for v in "$@"; do run $v $s $rep; done; done; done; }
boxi_group PROXOBSGWF PROXOBSEGWF_DOWN
boxi_group P2RAW300 P2RAW1000 P2RAW3000 P2COR300 P2COR1000 P2COR3000
for k in 1 3 10 30 100; do for p in P3BASE P3BIAS; do for s in $GAR; do run $p$k $s 701; done; done; done
for v in P3BASE1 P3BASE100; do for s in $GAR; do run $v $s 702; done; done
boxi_group PROXOBSEGWR PROXOBSEWF PROXOBSEGWF_NOGAIN
echo "$(date -Is) ALL DONE"
