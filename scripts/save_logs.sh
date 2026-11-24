#!/bin/bash
# Saves what every tmux window (tmux session c2) has printed into logs/ in the
# repo, so it can be read outside the container.
#   bash scripts/save_logs.sh
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$ROOT/logs"
for w in $(tmux list-windows -t c2 -F '#W' 2>/dev/null); do
  tmux capture-pane -p -J -S -20000 -t "c2:$w" > "$ROOT/logs/$w.txt"
  echo "logs/$w.txt  ($(wc -l < "$ROOT/logs/$w.txt") lines)"
done
