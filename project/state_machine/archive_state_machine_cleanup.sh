#!/usr/bin/env bash
set -euo pipefail

# archive_state_machine_cleanup.sh
#
# 默认只打印将要归档的文件，不真正移动。
#
# 预演：
#   bash archive_state_machine_cleanup.sh
#
# 真正执行：
#   RUN=1 bash archive_state_machine_cleanup.sh
#
# 若确认旧版 main_state.py / main_state_SH.py 等不再被启动脚本引用，再执行：
#   RUN=1 ARCHIVE_LEGACY=1 bash archive_state_machine_cleanup.sh

ROOT="/home/sunrise/project/state_machine"
cd "$ROOT"

TS="$(date +%Y%m%d_%H%M%S)"
ARCHIVE_DIR="_archive_state_machine_${TS}"

RUN="${RUN:-0}"
ARCHIVE_LEGACY="${ARCHIVE_LEGACY:-0}"

move_one() {
  local src="$1"
  local dst_dir="$2"

  if [ ! -e "$src" ]; then
    return 0
  fi

  mkdir -p "$ARCHIVE_DIR/$dst_dir"

  if [ "$RUN" = "1" ]; then
    mv -v "$src" "$ARCHIVE_DIR/$dst_dir/"
  else
    echo "[DRY-RUN] mv '$src' '$ARCHIVE_DIR/$dst_dir/'"
  fi
}

move_glob() {
  local pattern="$1"
  local dst_dir="$2"

  shopt -s nullglob
  local files=( $pattern )
  shopt -u nullglob

  for f in "${files[@]}"; do
    # 永远不移动当前主状态机
    if [ "$f" = "main_state_target3d.py" ]; then
      continue
    fi
    move_one "$f" "$dst_dir"
  done
}

echo "=== state_machine cleanup ==="
echo "ROOT=$ROOT"
echo "ARCHIVE_DIR=$ARCHIVE_DIR"
echo "RUN=$RUN"
echo "ARCHIVE_LEGACY=$ARCHIVE_LEGACY"
echo

echo "=== will keep in root ==="
echo "main_state_target3d.py"
echo "tag_span_monitor.py"
echo "interaction_feedback_node.py"
echo

# 历史备份
move_glob "main_state_target3d.py.bak_*" "backups"
move_glob "main_state_target3d.py.good_*" "backups"
move_glob "main_state_target3d_backup_*.py" "backups"
move_glob "rollback_20*_broken.py" "backups"
move_glob "rollback_20*" "backups"

# 补丁与回滚脚本
move_glob "patch_*.py" "patches"
move_glob "rollback_*.py" "rollbacks"

# README 和 zip 包
move_glob "README_step*.md" "readmes"
move_glob "step21*.zip" "packages"

# 中间生成版主状态机
move_glob "main_state_target3d_far2d_fixed.py" "generated_versions"
move_glob "main_state_target3d_step21*.py" "generated_versions"

# 安装脚本
move_glob "install_step21_fixed_bypass.py" "patches"

# 日志、pycache、临时目录
move_glob "*.log" "logs"
move_glob "__pycache__" "misc"
move_glob "o" "misc"

# 标定数据
move_glob "tag_calibration_*.csv" "calibration"

# 旧状态机，默认不动，除非 ARCHIVE_LEGACY=1
if [ "$ARCHIVE_LEGACY" = "1" ]; then
  move_glob "main_state.py" "legacy"
  move_glob "main_state_SH.py" "legacy"
  move_glob "main_state_relaxed.py" "legacy"
  move_glob "main_state_relaxed_old.py" "legacy"
  move_glob "main_state_relaxed_utf8.py" "legacy"
else
  echo
  echo "[INFO] legacy files not moved. To archive them:"
  echo "RUN=1 ARCHIVE_LEGACY=1 bash archive_state_machine_cleanup.sh"
fi

echo
if [ "$RUN" = "1" ]; then
  echo "[OK] Archive done: $ROOT/$ARCHIVE_DIR"
else
  echo "[DRY-RUN ONLY] No files moved."
  echo "Run with:"
  echo "  RUN=1 bash archive_state_machine_cleanup.sh"
fi
