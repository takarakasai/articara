#!/bin/bash
# g1diag.sh OUT: G1 WR10 with 5 kg at x=-0.20 (z 0.2, CoM about -26 mm): which part fails (11-29). Binary tu91 (has COM_BIAS_X).
O=${1:?out}; B=log/claude_g1rand_20260925/kyo46rs_walk_tu91
K="T_FLIGHT=0.06 RUN_Z_LEVEL=1 RUN_SWING_RISE=0.15 VX2=0 VX2_AT=24 VX2_RAMP=3 RUN_FOOT_XI_G=1.5 RUN_FOOT_KX=0 SENSE_PRED_TICKS=3 CP_RUN_CROSS_HOLD=0.02 SENSE_PRED_AUTO=16 SENSE_PRED_AUTO_ADD=3 SENSE_PRED_DITHER_T=1.0 PUSH_REPLAN=0.10"
P="PLANT_PAYLOAD=5,-0.20,0,0.2"
run() { n=$1; shift; r=$(STRIDES="0.072 0.096 0.12" log/claude_g1run_20261121/wr02.sh $O/$n $B $K $P "$@" 2>&1 | tail -1); echo "$n: $r"; }
run base
run norp PUSH_REPLAN=0
run cbm26 COM_BIAS_X=-0.026
run cbp26 COM_BIAS_X=0.026
run cbm26a8 COM_BIAS_X=-0.026 PUSH_REPLAN_ANKLE=0.8,1
echo DONE
