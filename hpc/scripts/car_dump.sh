#!/bin/bash
# Dump key physics params of the cluster car + the scr_server car assignment. Output: ~/ws_pilot/runs/car_cluster.txt
OUT=$HOME/ws_pilot/runs/car_cluster.txt
apptainer exec --cleanenv $HOME/ws_pilot/torcs-env.sif bash -c '
B=/usr/local/share/games/torcs
for f in $(find $B/cars -name "car1-ow1.xml"); do
  echo "=== $f"; grep -n -i -E "mass|Cx|Cz|frontal|\"mu\"|friction|maximum power|revs|ratio|wing|tickover|tire|rim|width|rpm\"" $f | head -90
done
echo "=== scr_server.xml"; grep -n -E "car name|section name=\"[0-9]\"" $B/drivers/scr_server/scr_server.xml | head -8
echo "=== cars list"; ls $B/cars | head -50' > $OUT 2>&1
wc -l $OUT
