set -eu
o=$(dirname "$0")
i=$1
bash "$o/run.sh" "base$i" scripts.spatial4R_pilot_cover "$o/base/$i" "$i"
bash "$o/run.sh" "grow$i" scripts.spatial4R_expand "$o/$i" "$i" "$o/base"
bash "$o/run.sh" "coverage$i" scripts.spatial4R_pilot_checks "$o/$i" coverage
python -B -c 'import json,sys; assert not any(v["bad"] for v in json.load(open(sys.argv[1])).values())' "$o/$i/coverage.json"
bash "$o/run.sh" "solve$i" scripts.spatial4R_pilot "$o/$i"
