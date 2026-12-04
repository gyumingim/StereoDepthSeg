#!/bin/bash
# usage: wait_log.sh LOGFILE [max_minutes]  -> waits until the log contains EXIT, prints progress summary
L=$1; M=${2:-120}
for i in $(seq 1 $((M * 4))); do grep -q EXIT "$L" && break; sleep 15; done
echo "results: $(grep -c RESULT "$L")  failed: $(grep -c '"ok": false' "$L")"; tail -1 "$L"
