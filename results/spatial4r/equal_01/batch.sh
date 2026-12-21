set -eu
o=$(dirname "$0")
i=$1
for phase in base grow audit solve online; do
  bash "$o/run.sh" "$phase$i" scripts.spatial4R_equal "$o" "$phase" "$i"
done
