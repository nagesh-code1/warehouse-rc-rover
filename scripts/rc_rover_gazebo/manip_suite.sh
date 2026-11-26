#!/usr/bin/env bash
# Repeated real-physics manipulation runs; prints one verdict line per run. Usage: manip_suite.sh "pick:item_01:PK1 ..."
W="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for run in $1; do
  IFS=: read -r phase item station <<< "$run"
  bash $W/manip_run.sh $phase $item $station > /dev/null 2>&1
  verdict=$(grep -E "^RESULT" $HOME/rc_test/$phase/out.txt)
  action=$(grep -E "^action" $HOME/rc_test/$phase/out.txt | cut -c1-110)
  endp=$(grep -E "^end:|GROUND" $HOME/rc_test/$phase/out.txt | tr '\n' ' ' | cut -c1-140)
  touch=$(grep -c "touch-down" $HOME/rc_test/$phase/arm_last.log)
  echo "$phase $item $station -> $verdict | $action | $endp | touchdown_logs=$touch"
  cp $HOME/rc_test/$phase/out.txt $HOME/rc_test/${phase}_${item}_${station}.txt
done
