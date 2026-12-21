set -eu
d=$(dirname "$0")
for i in {0..5}; do (
  for n in {1..220}; do
    if test -s "$d/expanded/$i/nominal.json"; then
      bash "$d/launch.sh" cross$i "$d/diagnose.py" "$i"
      exit
    fi
    if grep -q Traceback "$d/plan$i.log"; then exit 1; fi
    sleep 4
  done
) & done
wait
