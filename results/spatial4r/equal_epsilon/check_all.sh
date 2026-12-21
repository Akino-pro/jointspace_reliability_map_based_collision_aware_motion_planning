set -eu
d=$(dirname "$0")
for i in 0 1 2 3; do (
  bash "$d/launch.sh" shift$i "$d/check.py" "$i" 01
  for e in 05 10 20; do
    for n in {1..180}; do
      if test -s "$d/$e/$i/selection.json"; then break; fi
      sleep 3
    done
    bash "$d/launch.sh" check${i}_$e "$d/check.py" "$i" "$e"
  done
) & done
wait
