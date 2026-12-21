set -eu
v=$(dirname "$0")
i=$1
f="$v/expanded/$i"
mkdir "$f/original_attempt"
mv "$f"/{00,01,10,11}.json "$f/original_attempt/"
bash "$v/launch.sh" validated$i "$v/plan.py" "$i" validated
bash "$v/launch.sh" cross$i "$v/diagnose.py" "$i"
