#!/bin/bash
# runs inside the Linux machine: mesh once, then four cases. About 25 minutes each on 8 threads.
cd "$(dirname "$0")"
python3 cfd.py mesh || exit 1
for q in "120 0" "120 6" "200 0" "200 3"; do python3 cfd.py run $q || echo "FAILED $q"; done; echo CFD-finished
