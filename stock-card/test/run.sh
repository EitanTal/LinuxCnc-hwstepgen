#!/bin/bash
# run.sh CASE [simulator options]    one LinuxCNC run with the simulated stock card, without a screen
here=$(cd "$(dirname "$0")" && pwd); cd "$here"
pidof rtapi_app milltask >/dev/null && { echo "LinuxCNC is already open"; exit 1; }
. /home/pi/mycnc/linuxcnc/scripts/rip-environment >/dev/null
export CASE=$1 RESULT=$here/out/$1-linuxcnc.json; shift; mkdir -p out; rm -f "$RESULT" out/$CASE-card.json
export RNR_DEVICE=
if [ "$1" = real ]; then sim=; else export RNR_DEVICE=sim:/tmp/simstock.sock; python3 simstock.py /tmp/simstock.sock out/$CASE-card.json "$@" & sim=$!; fi
timeout 100 linuxcnc test.ini > out/$CASE.log 2>&1 </dev/null
[ -n "$sim" ] && for i in 1 2 3 4 5 6 7 8 9 10; do kill -0 $sim 2>/dev/null || break; sleep 0.2; done; [ -n "$sim" ] && kill $sim 2>/dev/null
python3 - <<P
import json
for w in ('linuxcnc',) if '$RNR_DEVICE'=='' else ('linuxcnc','card'):
    try: d=json.load(open('out/$CASE-%s.json'%w))
    except Exception as x: print(w, 'NO RESULT', x); continue
    t=d.pop('trace',None); d['out_log']=d.get('out_log',[])[-6:]
    if w=='linuxcnc': q=d.pop('queue'); d['queue']=(min(q),max(q),q[-3:]) if q else None; d.pop('out_log')
    print(w, json.dumps(d))
P
