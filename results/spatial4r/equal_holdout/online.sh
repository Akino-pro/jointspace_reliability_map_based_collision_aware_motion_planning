set -eu
d=$(dirname "$0")
for i in {0..5}; do (
  for n in {1..150}; do
    if grep -q additional_s "$d/expanded/$i/cover.json" 2>/dev/null; then
      bash "$d/launch.sh" plan$i "$d/plan.py" "$i"
      exit
    fi
    sleep 2
  done
) & done
for i in 0 1 2; do (
  for j in $i $((i+3)); do
    for n in {1..150}; do
      if grep -q additional_s "$d/expanded/$j/cover.json" 2>/dev/null; then
        bash "$d/launch.sh" high$j "$d/plan.py" "$j" high
        break
      fi
      sleep 2
    done
  done
) & done
wait
