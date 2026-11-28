#!/bin/bash
# ank_batt.sh: the kr05.sh battery for KR06 + PUSH_REPLAN_ANKLE=0.4,1 (sets a, b) and =1.0,1 (set a), binary tu91.
cd /home/takara/work/dp/articara; L=log/claude_kyo46rs_run_20261127
export WALK_BIN=log/claude_g1rand_20260925/kyo46rs_walk_tu91
RUN=$L/kr06.sh EXTRA="PUSH_REPLAN_ANKLE=0.4,1" $L/kr05.sh $L/kr05a4_a > $L/kr05a4_a.txt
SEED0=16 RUN=$L/kr06.sh EXTRA="PUSH_REPLAN_ANKLE=0.4,1" $L/kr05.sh $L/kr05a4_b > $L/kr05a4_b.txt
RUN=$L/kr06.sh EXTRA="PUSH_REPLAN_ANKLE=1.0,1" $L/kr05.sh $L/kr05a10_a > $L/kr05a10_a.txt
echo done > $L/ank_batt.done
