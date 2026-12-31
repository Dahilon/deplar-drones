#!/bin/sh
# Mesh, then the four cases the study uses: 120 and 200 km/h, straight and at the angle each speed needs. About half an hour on 4 free processor cores.
set -e
cd "$(dirname "$0")"
python3 prep.py
python3 cfd.py mesh
for c in "120 0" "120 6" "200 0" "200 3"; do python3 cfd.py run $c; done
python3 cfd.py table
