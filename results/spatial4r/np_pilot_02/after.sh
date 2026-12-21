set -eu
o=$(dirname "$0")
i=$1
for n in {1..300}; do
    test -s "$o/$i/coverage.json" && break
    sleep 1
done
test -s "$o/$i/coverage.json"
python -B -c 'import json,sys; assert not any(v["bad"] for v in json.load(open(sys.argv[1])).values())' "$o/$i/coverage.json"
for mode in audit fixed; do
    bash "$o/run.sh" "$mode$i" scripts.spatial4R_pilot_replay "$o/$i" "$mode" "${@:2}"
done
bash "$o/run.sh" "solve$i" scripts.spatial4R_pilot "$o/$i"
bash "$o/run.sh" "online$i" scripts.spatial4R_pilot_replay "$o/$i" online "${@:2}"
