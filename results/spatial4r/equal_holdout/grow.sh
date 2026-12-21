set -eu
d=$(dirname "$0")
for i in {0..5}; do (
  for n in {1..120}; do
    if test -s "$d/$i/coverage.json"; then
      bash "$d/launch.sh" grow$i "$d/grow.py" "$i"
      exit
    fi
    if grep -q Traceback "$d/base$i.log"; then exit 1; fi
    sleep 3
  done
) & done
wait
