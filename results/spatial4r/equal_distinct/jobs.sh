set -eu
v=$(dirname "$0")
for i in "$@"; do (
  for n in {1..100}; do
    if grep -q additional_s "$v/expanded/$i/cover.json" 2>/dev/null; then
      bash "$v/launch.sh" new$i "$v/screen.py" new "$i"
      if grep -q '"eligible": true' "$v/new$i.json"; then
        (bash "$v/launch.sh" audit$i -m scripts.spatial4R_pilot_replay "$v/expanded/$i" audit &&
          bash "$v/launch.sh" high$i "$v/plan.py" "$i" high) &
        bash "$v/launch.sh" plan$i "$v/plan.py" "$i"
        bash "$v/launch.sh" cross$i "$v/diagnose.py" "$i"
        wait
      fi
      exit
    fi
    sleep 3
  done
) & done
wait
