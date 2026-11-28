#!/bin/bash
# g1ank.sh OUT: G1 WR10 with a 5 kg payload at x (z 0.2) × PUSH_REPLAN_ANKLE ax (11-29, the kyo KR08 fix on G1).
# Run from the articara root. x "none" = no payload.
O=${1:?out}; B=log/claude_g1rand_20260925/kyo46rs_walk_tu88
K="T_FLIGHT=0.06 RUN_Z_LEVEL=1 RUN_SWING_RISE=0.15 VX2=0 VX2_AT=24 VX2_RAMP=3 RUN_FOOT_XI_G=1.5 RUN_FOOT_KX=0 SENSE_PRED_TICKS=3 CP_RUN_CROSS_HOLD=0.02 SENSE_PRED_AUTO=16 SENSE_PRED_AUTO_ADD=3 SENSE_PRED_DITHER_T=1.0 PUSH_REPLAN=0.10"
for x in ${XS:-none 0.10 0 -0.10 -0.20}; do for ax in ${AXS:-0 0.4 0.8}; do
  P=; [ $x != none ] && P="PLANT_PAYLOAD=5,$x,0,0.2"
  r=$(STRIDES="0.072 0.096 0.12" log/claude_g1run_20261121/wr02.sh $O/x${x}_a$ax $B $K $P PUSH_REPLAN_ANKLE=$ax,1 2>&1 | tail -1)
  echo "x $x ax $ax: $r"
done; done
echo DONE
