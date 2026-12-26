#!/bin/zsh
# SPDX-License-Identifier: GPL-3.0-only
# Unattended pipeline for one run: train until TRAIN_END (resuming from the last
# checkpoint after a crash or a power cut), record the replay alongside, then score
# the final policies, pick each skill's best snapshot (best.py), score those and
# export the emotes as keyframe tables (keyframes.py).
# Safe to start again at any time: it resumes, and does nothing once the run is DONE.
#
#   RUN=v7 TRAIN_END="2026-12-21 05:40" rl/overnight.sh
set -u
REPO=${0:A:h:h}
cd "$REPO" || exit 1
RUN=${RUN:-v7}
TRAIN_END=${TRAIN_END:-"2026-12-21 05:40"}
PORT=${PORT:-8765}
PY=rl/.venv/bin/python
RD=rl/runs/$RUN
LOG=rl/overnight-$RUN.log
end=$(date -j -f "%Y-%m-%d %H:%M" "$TRAIN_END" +%s) || exit 1
log() { print -r -- "$(date '+%F %T') $*" >> $LOG }

[[ -f $RD/DONE ]] && exit 0
mkdir -p $RD
# One pipeline per run: a live pid in the pidfile that is still this script wins.
if [[ -f $RD/overnight.pid ]]; then
  old=$(<$RD/overnight.pid)
  ps -p $old -o command= 2>/dev/null | grep -q overnight.sh && exit 0
fi
print $$ > $RD/overnight.pid
caffeinate -is -w $$ &

log "pipeline start (pid $$), training until $TRAIN_END"
tries=0
while true; do
  now=$(date +%s); mins=$(( (end - now) / 60 ))
  (( mins < 3 )) && break
  if pgrep -f "rl/train.py --run $RUN " >/dev/null; then sleep 60; continue; fi
  resume=(); [[ -n ${INIT:-} ]] && resume=(--init-from $INIT)  # start from another run's policies
  [[ -f $RD/latest.pt ]] && resume=(--resume)
  log "train: $mins min left ${resume[*]}"
  $PY rl/train.py --run $RUN --iters 1000000 --minutes $mins --port $PORT $resume >> rl/runs-$RUN.log 2>&1 &
  tp=$!
  # The replay recorder runs alongside once the trainer has written layout.json.
  for i in {1..90}; do [[ -f $RD/layout.json ]] && break; sleep 2; done
  pkill -f "rl/record.py $RUN --watch" 2>/dev/null
  $PY rl/record.py $RUN --watch >> rl/record-$RUN.log 2>&1 &
  rp=$!
  wait $tp; code=$?
  kill $rp 2>/dev/null
  log "train exited with $code"
  (( end - $(date +%s) < 180 )) && break
  (( tries++ ))
  if (( tries > 20 )); then log "too many restarts, moving on"; break; fi
  sleep 30
done

pkill -f "rl/record.py $RUN --watch" 2>/dev/null
log "final replay"
$PY rl/record.py $RUN >> rl/record-$RUN.log 2>&1
log "scorecard of the final policies"
$PY rl/evaluate.py $RUN --baseline > $RD/scorecard.txt 2>&1
log "picking the best snapshot per skill"
$PY rl/best.py $RUN > $RD/best.txt 2>&1
$PY rl/evaluate.py $RUN --which best > $RD/scorecard-best.txt 2>&1
log "emote keyframe tables"
$PY rl/keyframes.py $RUN --which best > $RD/keyframes.txt 2>&1
touch $RD/DONE
log "done"
# The login agent that restarts this after a reboot is not needed any more.
PLIST=~/Library/LaunchAgents/com.sarama.overnight.plist
if [[ -f $PLIST ]]; then
  rm -f $PLIST
  launchctl bootout gui/$(id -u)/com.sarama.overnight 2>/dev/null  # last: ends this job if launchd started it
fi
