#!/bin/bash
OUT=$HOME/ws_pilot/runs/car_cluster3.txt
apptainer exec --cleanenv $HOME/ws_pilot/torcs-env.sif bash -c '
echo "=== /usr/local/bin/torcs"; cat /usr/local/bin/torcs | head -40
echo "=== /usr/local/torcs tree"; ls /usr/local/torcs /usr/local/torcs/bin /usr/local/torcs/lib 2>&1 | head -30
echo "=== binaries"; ls -l /usr/local/torcs/bin/* /usr/local/bin/torcs* /usr/local/lib/torcs/torcs-bin 2>&1 | head
echo "=== env"; env | grep -i -E "torcs|LD_LIB|PATH" | head' > $OUT 2>&1
wc -l $OUT
