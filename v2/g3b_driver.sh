#!/bin/bash
# Reruns the G3b flights not yet in runs/g3b_partial.jsonl, waiting out Codex usage limits (PREREG Amendment 6).
cd "$(dirname "$0")"
export REC_DIR=/tmp/swarm_rec; mkdir -p $REC_DIR
while true; do
  n=$(grep -c . runs/g3b_partial.jsonl)
  echo "$(date '+%m-%d %H:%M') $n of 80 flights done"
  [ "$n" -ge 80 ] && break
  if timeout 90 codex exec --skip-git-repo-check -s workspace-write -C /tmp "reply ok" < /dev/null 2>&1 | grep -q "usage limit"; then
    echo "$(date '+%m-%d %H:%M') codex limited, waiting 20 min"; sleep 1200; continue
  fi
  cp runs/g3b_partial.jsonl /tmp/swarm_g3b.jsonl
  python3 g2.py --seeds 110 150 --arms llm --scens changed changed+lost --out /tmp/swarm_g3b.json --record --record-first 0 \
     --procs 6 --partial /tmp/swarm_g3b.jsonl --mirror runs/g3b_partial.jsonl
done
python3 eval_g3b.py runs/g3b_partial.jsonl
