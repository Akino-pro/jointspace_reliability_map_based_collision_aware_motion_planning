set -eu
d=$(dirname "$0")
for i in 0 1 2 3; do (
  for n in {1..180}; do
    if grep -q '^length success' "$d/wide$i.log" 2>/dev/null && [[ $(grep -l '^length success' "$d"/run${i}_*.log 2>/dev/null|wc -l) == 3 ]]; then
      sleep 2
      bash "$d/launch.sh" eval$i "$d/evaluate.py" "$i"
      exit
    fi
    sleep 3
  done
  exit 1
) & done
wait
