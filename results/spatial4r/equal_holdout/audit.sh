set -eu
d=$(dirname "$0")
for i in 0 4 2 5 1 3; do
  for n in {1..60}; do
    if grep -q additional_s "$d/expanded/$i/cover.json" 2>/dev/null; then
      bash "$d/launch.sh" audit$i -m scripts.spatial4R_pilot_replay "$d/expanded/$i" audit
      break
    fi
    sleep 2
  done
done
