#!/bin/bash
# k8_batt.sh: the kr05.sh battery for KR08 (kr08.sh), sets a and b.
cd /home/takara/work/dp/articara; L=log/claude_kyo46rs_run_20261127
RUN=$L/kr08.sh $L/kr05.sh $L/kr05k8_a > $L/kr05k8_a.txt
SEED0=16 RUN=$L/kr08.sh $L/kr05.sh $L/kr05k8_b > $L/kr05k8_b.txt
echo done > $L/k8_batt.done
