set -eu
d=$(dirname "$0")
export PYTHONPATH="$PWD"
python -B "$d/decide.py"
i=$(python -c "import json;print(json.load(open('$d/decision.json'))['pilot'])")
if [[ $i == None ]]; then exit; fi
for m in length kinematic collision connected; do bash "$d/launch.sh" "$m" "$d/plan.py" "$i" "$m" validated & done
wait
bash "$d/launch.sh" replay "$d/evaluate.py"
bash "$d/launch.sh" route "$d/path_weights.py" reserve "$i"
