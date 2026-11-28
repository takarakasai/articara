#!/bin/bash
# kr08.sh OUTDIR [K=V ...]: the kyo46rs running candidate KR08 (11-28) = KR07 (kr07.sh) + PUSH_REPLAN_ANKLE=0.4,1 (the backward
# push re-plan credits the ankle with 40 % of the sole's half length before it carries the DCM error forward: a steady lag no
# longer cuts the step; with it the CoM offset of KR07 is no longer on a cliff, -3 mm runs at 96 %).
D=$(cd "$(dirname "$0")" && pwd); O=${1:?outdir}; shift
exec $D/kr07.sh $O PUSH_REPLAN_ANKLE=0.4,1 "$@"
