set -eu
d=$(dirname "$0")
for i in "$@"; do (
  bash "$d/launch.sh" retry$i -m scripts.spatial4R_equal "$d" grow "$i"
  bash "$d/launch.sh" grow$i "$d/grow.py" "$i"
) & done
wait
