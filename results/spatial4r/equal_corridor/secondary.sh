set -eu
d=$(dirname "$0")
for m in length kinematic collision connected; do bash "$d/launch.sh" secondary_$m "$d/plan.py" 7 "$m" validated & done
wait
bash "$d/launch.sh" secondary_replay "$d/secondary.py"
bash "$d/launch.sh" secondary_route "$d/path_weights.py" reserve 7
