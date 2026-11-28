#!/bin/bash
# g1a8_batt.sh: G1 WR10 vs WR10 + PUSH_REPLAN_ANKLE=0.8,1 on the 20-condition wr05.sh battery, seeds 1..16 and 17..32 (11-29).
# Run from the articara root. Outputs $D/w10_{a,b}, $D/w10a8_{a,b} and their totals in $D/g1a8_batt.txt.
D=log/claude_kyo46rs_run_20261127; B=log/claude_g1rand_20260925/kyo46rs_walk_tu88; W=log/claude_g1run_20261121/wr05.sh
K="RUN_FOOT_XI_G=1.5 RUN_FOOT_KX=0 SENSE_PRED_TICKS=3 CP_RUN_CROSS_HOLD=0.02 SENSE_PRED_AUTO=16 SENSE_PRED_AUTO_ADD=3 SENSE_PRED_DITHER_T=1.0 PUSH_REPLAN=0.10"
for s in a b; do S0=0; [ $s = b ] && S0=16
  SEED0=$S0 EXTRA="$K PUSH_REPLAN_ANKLE=0.8,1" $W $D/w10a8_$s $B > $D/w10a8_$s.txt 2>&1; echo "w10a8_$s: $(tail -1 $D/w10a8_$s.txt)"
  SEED0=$S0 EXTRA="$K" $W $D/w10_$s $B > $D/w10_$s.txt 2>&1; echo "w10_$s: $(tail -1 $D/w10_$s.txt)"
done; echo DONE
