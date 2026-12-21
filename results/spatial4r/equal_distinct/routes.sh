set -eu
v=$(dirname "$0")
for k in dev2 dev3 old3 old4 old5 new2 new3 new0 new1 new4; do
  g=${k%?}; i=${k: -1}
  if [[ $g == new ]]; then
    while ! test -s "$v/expanded/$i/nominal.json"; do
      sleep 5
    done
  fi
  bash "$v/launch.sh" route_$k "$v/path_weights.py" "$g" "$i"
done
