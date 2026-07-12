#!/usr/bin/env bash
set -euo pipefail

SESSION="${SESSION:-target3d_test}"
LOG_ROOT="${LOG_ROOT:-/home/sunrise/project/logs}"
CURRENT_FILE="${LOG_ROOT}/${SESSION}_current_log_dir.txt"

usage() {
  echo "Usage:"
  echo "  bash target3d_log_all.sh start"
  echo "  bash target3d_log_all.sh stop"
  echo "  bash target3d_log_all.sh status"
}

require_session() {
  if ! tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "[ERROR] tmux session not found: $SESSION"
    echo "[HINT] start closed loop first, then run this logger."
    exit 1
  fi
}

safe_name() {
  echo "$1" | tr -c 'A-Za-z0-9_.-' '_'
}

start_logging() {
  require_session
  mkdir -p "$LOG_ROOT"

  TS="$(date +%Y%m%d_%H%M%S)"
  LOG_DIR="${LOG_ROOT}/target3d_tmux_${TS}"
  mkdir -p "$LOG_DIR"
  echo "$LOG_DIR" > "$CURRENT_FILE"

  echo "[STEP] logging tmux session: $SESSION"
  echo "[STEP] log dir: $LOG_DIR"

  tmux list-windows -t "$SESSION" -F '#I #{window_name}' | while read -r IDX NAME; do
    SAFE="$(safe_name "${IDX}_${NAME}")"
    LOG_FILE="${LOG_DIR}/${SAFE}.log"

    {
      echo "========== ${SESSION}:${IDX} ${NAME} =========="
      echo "========== capture started at $(date '+%F %T') =========="
      echo
    } > "$LOG_FILE"

    # Save existing visible/scrollback content first.
    tmux capture-pane -t "${SESSION}:${IDX}" -p -S - >> "$LOG_FILE" 2>/dev/null || true

    {
      echo
      echo "========== live pipe starts at $(date '+%F %T') =========="
      echo
    } >> "$LOG_FILE"

    # Start live logging. -o avoids duplicate pipe if already active.
    tmux pipe-pane -o -t "${SESSION}:${IDX}" "cat >> '$LOG_FILE'"
    echo "[OK] ${SESSION}:${IDX} ${NAME} -> $LOG_FILE"
  done

  echo
  echo "[DONE] logging started"
  echo "[INFO] after test, run:"
  echo "  bash $0 stop"
  echo "[INFO] current log dir:"
  echo "  $LOG_DIR"
}

stop_logging() {
  require_session

  echo "[STEP] stop tmux logging: $SESSION"
  tmux list-windows -t "$SESSION" -F '#I #{window_name}' | while read -r IDX NAME; do
    tmux pipe-pane -t "${SESSION}:${IDX}"
    echo "[OK] stopped ${SESSION}:${IDX} ${NAME}"
  done

  if [ -f "$CURRENT_FILE" ]; then
    LOG_DIR="$(cat "$CURRENT_FILE")"
    echo
    echo "[DONE] logging stopped"
    echo "[INFO] log dir: $LOG_DIR"
    echo "[INFO] package logs with:"
    echo "  cd \"$LOG_DIR\" && tar -czf ../$(basename "$LOG_DIR").tar.gz ."
  else
    echo "[DONE] logging stopped"
  fi
}

status_logging() {
  require_session
  echo "[INFO] windows:"
  tmux list-windows -t "$SESSION" -F '#I #{window_name}'
  if [ -f "$CURRENT_FILE" ]; then
    echo "[INFO] current log dir: $(cat "$CURRENT_FILE")"
  fi
}

case "${1:-}" in
  start) start_logging ;;
  stop) stop_logging ;;
  status) status_logging ;;
  *) usage; exit 1 ;;
esac
