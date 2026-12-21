set -eu
d=$(dirname "$0")
for i in {5..9}; do (
 for n in {1..100}; do
  if grep -q additional_s "$d/expanded/$i/cover.json" 2>/dev/null; then
   bash "$d/launch.sh" reserve$i "$d/probe.py" reserve "$i"
   exit
  fi
  if grep -q Traceback "$d/grow$i.log" 2>/dev/null; then exit 1; fi
  sleep 3
 done
) & done
wait
