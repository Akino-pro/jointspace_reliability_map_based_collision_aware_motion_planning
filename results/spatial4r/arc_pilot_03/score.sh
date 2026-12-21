set -eu
o=$(dirname "$0")
i=$1
bash "$o/run.sh" "select$i" scripts.spatial4R_arc select "$o" "$i"
bash "$o/run.sh" "replay$i" scripts.spatial4R_arc replay "$o" "$i" "${@:2}"
