set -eu
d=$(dirname "$0")
for e in 05 10 20; do
  bash "$d/launch.sh" run2_$e "$d/run.py" 2 "$e" &
  (for i in 1 0 3; do bash "$d/launch.sh" run${i}_$e "$d/run.py" "$i" "$e"; done) &
done
wait
