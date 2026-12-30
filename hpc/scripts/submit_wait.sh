#!/bin/bash
# Usage: submit_wait.sh <sbatch file> <result dir glob prefix, e.g. ws-expert> ; submits, waits until the job leaves the queue, prints summary.txt
cd ~/ws_pilot/code || exit 1
JID=$(sbatch --parsable "$1") || exit 1
echo "submitted $JID"
while squeue -h -j "${JID%%;*}" 2>/dev/null | grep -q .; do sleep 10; done
D=$(ls -td ~/ws_pilot/runs/$2-*/ 2>/dev/null | head -1)
echo "done $JID dir=$D"
cat "${D}summary.txt" 2>/dev/null
