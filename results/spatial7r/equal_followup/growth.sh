set -eu
z=$(dirname "$0")
for i in 0 1 2 3 4; do
    export EQUAL7R_OUTPUT="$z/$i"
    mkdir -p "$EQUAL7R_OUTPUT"
    if [[ ! -f "$z/$i/check.json" ]]; then
        echo "$(date -Iseconds) expand $i"
        bash "$z/../equal_pilot/run.sh" "$z/grow.py" > "$z/$i/grow.log" 2>&1 || tail -7 "$z/$i/grow.log"
    fi
done
echo "growth finished"
