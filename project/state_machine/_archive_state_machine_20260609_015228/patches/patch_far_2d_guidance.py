#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''
patch_far_2d_guidance.py

给 main_state_target3d.py 增加远距离二维 AprilTag 引导：
- 4m 外 / 深度无效 / target_3d 暂不可用，但 /detections 能看到当前 ID 时：
  根据 AprilTag 在图像中的横向位置发布 FORWARD_STEP / MICRO_LEFT / MICRO_RIGHT。
- |u - 640| <= 260 px 时直接 FORWARD_STEP，远距离横向容忍明显大于 3m 外 50cm。
- /target_3d 恢复到可用深度区后，原 3D 精确导航自动接管。

运行：
  python3 patch_far_2d_guidance.py
'''

from pathlib import Path
import re
import shutil
import time

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_far_2d_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def insert_import(s: str) -> str:
    if "from apriltag_msgs.msg import AprilTagDetectionArray" in s:
        return s
    anchor = "from std_msgs.msg import String, Int32, Bool\n"
    if anchor not in s:
        raise RuntimeError("找不到 std_msgs import 行")
    return s.replace(anchor, anchor + "from apriltag_msgs.msg import AprilTagDetectionArray\n", 1)


def insert_params(s: str) -> str:
    if "self.far_2d_deadband_px" in s:
        s = re.sub(r"self\.far_2d_center_x_px\s*=\s*[0-9.]+",
                   "self.far_2d_center_x_px = 640.0", s, count=1)
        s = re.sub(r"self\.far_2d_deadband_px\s*=\s*[0-9.]+",
                   "self.far_2d_deadband_px = 260.0", s, count=1)
        s = re.sub(r"self\.far_2d_cmd_interval\s*=\s*[0-9.]+",
                   "self.far_2d_cmd_interval = 0.80", s, count=1)
        s = re.sub(r"self\.detection2d_timeout\s*=\s*[0-9.]+",
                   "self.detection2d_timeout = 1.20", s, count=1)
        return s

    anchor = "        self.search_cmd = 'SEARCH_LEFT'\n"
    if anchor not in s:
        raise RuntimeError("找不到 self.search_cmd = 'SEARCH_LEFT' 插入位置")

    insert = '''        self.search_cmd = 'SEARCH_LEFT'

        # =========================
        # FAR 2D GUIDANCE 参数
        # 深度无效 / 超范围但二维 AprilTag 仍可见时，用图像中心偏差远距离粗引导。
        # 图像宽度按 1280 处理，中心约 640 px。
        # 260 px 是远距离宽容区，等效横向范围明显大于 4m 处 0.50m。
        # 最终停车仍由 3D ARRIVED 阈值控制。
        # =========================
        self.far_2d_center_x_px = 640.0
        self.far_2d_deadband_px = 260.0
        self.far_2d_cmd_interval = 0.80
        self.detection2d_timeout = 1.20
        self.current_detection2d = None
        self.last_detection2d_time = None
        self.last_far_2d_cmd_time = 0.0
'''
    return s.replace(anchor, insert, 1)


def insert_subscription(s: str) -> str:
    if "self.detections2d_sub" in s:
        return s

    anchor = '''        self.target3d_sub = self.create_subscription(
            String,
            '/target_3d',
            self.target3d_callback,
            10
        )

'''
    if anchor not in s:
        raise RuntimeError("找不到 target3d_sub 订阅块")

    insert = anchor + '''        self.detections2d_sub = self.create_subscription(
            AprilTagDetectionArray,
            '/detections',
            self.detections2d_callback,
            10
        )

'''
    return s.replace(anchor, insert, 1)


def insert_2d_methods(s: str) -> str:
    if "def detections2d_callback" in s:
        return s

    anchor = "    def target3d_callback(self, msg: String):\n"
    if anchor not in s:
        raise RuntimeError("找不到 target3d_callback 插入位置")

    methods = '''    def _detection_id_to_int(self, det):
        raw = getattr(det, 'id', None)
        if raw is None:
            return None
        try:
            if hasattr(raw, '__len__') and not isinstance(raw, (str, bytes)):
                if len(raw) == 0:
                    return None
                raw = raw[0]
            return int(raw)
        except Exception:
            return None

    def _detection_center_uv(self, det):
        # 兼容 det.centre / det.center / det.corners 三种字段。
        try:
            if hasattr(det, 'centre'):
                return float(det.centre.x), float(det.centre.y)
            if hasattr(det, 'center'):
                return float(det.center.x), float(det.center.y)
            if hasattr(det, 'corners') and len(det.corners) > 0:
                xs = [float(p.x) for p in det.corners]
                ys = [float(p.y) for p in det.corners]
                return sum(xs) / len(xs), sum(ys) / len(ys)
        except Exception:
            return None
        return None

    def detections2d_callback(self, msg: AprilTagDetectionArray):
        if self.target_id is None:
            return

        best = None
        best_margin = -1.0

        for det in msg.detections:
            det_id = self._detection_id_to_int(det)
            if det_id is None or int(det_id) != int(self.target_id):
                continue

            uv = self._detection_center_uv(det)
            if uv is None:
                continue

            try:
                margin = float(getattr(det, 'decision_margin', 0.0))
            except Exception:
                margin = 0.0

            if best is None or margin > best_margin:
                best = (det_id, uv[0], uv[1], margin)
                best_margin = margin

        if best is None:
            return

        det_id, u, v, margin = best
        self.current_detection2d = {
            'id': int(det_id),
            'u': float(u),
            'v': float(v),
            'decision_margin': float(margin),
        }
        self.last_detection2d_time = time.time()

    def detection2d_fresh(self):
        if self.current_detection2d is None:
            return False
        if self.last_detection2d_time is None:
            return False
        if self.target_id is None:
            return False
        if int(self.current_detection2d.get('id', -999999)) != int(self.target_id):
            return False
        return (time.time() - self.last_detection2d_time) <= self.detection2d_timeout

    def decide_far_2d_cmd(self):
        d = self.current_detection2d or {}
        u = float(d.get('u', self.far_2d_center_x_px))
        err_px = u - self.far_2d_center_x_px

        # 远距离二维粗引导：中心宽容区很大，避免 4m 外反复左右修正。
        if abs(err_px) <= self.far_2d_deadband_px:
            return 'FORWARD_STEP', err_px, 'FAR_2D_FORWARD_WIDE_CENTER'

        # 如果实车发现方向相反，只交换这两行。
        if err_px > 0:
            return 'MICRO_RIGHT', err_px, 'FAR_2D_CORRECT_RIGHT'
        return 'MICRO_LEFT', err_px, 'FAR_2D_CORRECT_LEFT'

    def handle_far_2d_guidance(self, return_state: State, allow_with_target3d: bool = False):
        # allow_with_target3d=False: 仅在 /target_3d 不新鲜时启用。
        # allow_with_target3d=True: /target_3d 新鲜但 OUT_OF_RANGE / DEPTH_INVALID 时也允许 2D 接管。
        if (not allow_with_target3d) and self.target3d_fresh():
            return False

        if not self.detection2d_fresh():
            return False

        now = time.time()
        cmd, err_px, phase = self.decide_far_2d_cmd()

        if now - self.last_far_2d_cmd_time >= self.far_2d_cmd_interval:
            self.publish_cmd(cmd)
            self.last_far_2d_cmd_time = now
            self.get_logger().info(
                f'{phase}: cmd={cmd}, id={self.target_id}, '
                f'u_error={err_px:.1f}px, deadband={self.far_2d_deadband_px:.1f}px. '
                f'2D guidance active; waiting for usable /target_3d, then return to {return_state.name}.'
            )
        else:
            self.publish_cmd('STOP')

        return True

'''
    return s.replace(anchor, methods + anchor, 1)


def patch_not_fresh_branch(s: str) -> str:
    marker = "if self.handle_far_2d_guidance(State.RETURN_HOME if is_return else State.NAV_TO_TAG):"
    if marker in s:
        return s

    old = '''        if not self.target3d_fresh():
            if is_return:
'''
    new = '''        if not self.target3d_fresh():
            # /target_3d 暂不可用时，如果二维 AprilTag 仍可见，
            # 用 FAR_2D_GUIDANCE 先粗引导接近。
            if self.handle_far_2d_guidance(State.RETURN_HOME if is_return else State.NAV_TO_TAG):
                return

            if is_return:
'''
    if old not in s:
        raise RuntimeError("找不到 handle_nav_logic 里的 if not self.target3d_fresh() 分支")
    return s.replace(old, new, 1)


def patch_bad_alignment_branch(s: str) -> str:
    marker = "phase in ['DEPTH_INVALID', 'OUT_OF_RANGE'] and self.handle_far_2d_guidance"
    if marker in s:
        return s

    old = '''        if bad_alignment:
            self.publish_cmd('STOP')
            self.log_waiting(
                f'{prefix}{phase}: bad alignment / invalid XZ. '
                f'STOP. X={t["x"]:.3f}m, Z={t["z"]:.3f}m'
            )
            return
'''
    new = '''        if bad_alignment:
            # 如果 /target_3d 仍有消息，但深度阶段是 DEPTH_INVALID / OUT_OF_RANGE，
            # 不直接 STOP；只要二维 AprilTag 仍可见，就交给 FAR_2D_GUIDANCE 粗引导。
            if phase in ['DEPTH_INVALID', 'OUT_OF_RANGE'] and self.handle_far_2d_guidance(
                State.RETURN_HOME if is_return else State.NAV_TO_TAG,
                allow_with_target3d=True
            ):
                return

            self.publish_cmd('STOP')
            self.log_waiting(
                f'{prefix}{phase}: bad alignment / invalid XZ. '
                f'STOP. X={t["x"]:.3f}m, Z={t["z"]:.3f}m'
            )
            return
'''
    if old not in s:
        raise RuntimeError("找不到 bad_alignment 分支，可能代码结构已变化")
    return s.replace(old, new, 1)


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = insert_import(s)
    s = insert_params(s)
    s = insert_subscription(s)
    s = insert_2d_methods(s)
    s = patch_not_fresh_branch(s)
    s = patch_bad_alignment_branch(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 已加入远距离二维 AprilTag 引导")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 规则：")
    print("     /target_3d 可用且 Z<=4.2m: 继续用原 3D X/Z 导航")
    print("     /target_3d 无效或 OUT_OF_RANGE，但 /detections 看到当前 ID:")
    print("         |u-640| <= 260px -> FORWARD_STEP")
    print("         u-640 > 260px   -> MICRO_RIGHT")
    print("         u-640 < -260px  -> MICRO_LEFT")
    print("[OK] 最终停车阈值没有修改")


if __name__ == "__main__":
    main()
