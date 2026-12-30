#!/bin/bash
# Which car does scr_server really use in the cluster image? (all scr_server.xml copies, car dirs, trb1 key params)
OUT=$HOME/ws_pilot/runs/car_cluster2.txt
apptainer exec --cleanenv $HOME/ws_pilot/torcs-env.sif bash -c '
for f in $(find /usr/local -name "scr_server.xml"); do echo "=== $f"; grep -n -E "car name|section name=\"[0-9]+\"" $f | head -12; done
echo "=== cars dirs"; for d in $(find /usr/local -type d -name cars); do echo $d; ls $d | tr "\n" " "; echo; done
f=$(find /usr/local -name "car1-trb1.xml" | head -1); echo "=== $f"
grep -n -i -E "\"mass\"|revs maxi|revs limiter|maximum power|Cx\"|Cz\"|wing area|\"mu\"|ratio\" min" $f | head -40' > $OUT 2>&1
wc -l $OUT
