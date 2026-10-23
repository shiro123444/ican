#!/usr/bin/env python3
"""给出厂 go.py 打一个"多圈人行道"补丁（幂等，可重复执行）。

问题：go.py 里 `self._crosswalk_handled` 一旦触发就**再不复位**，
      所以一次运行 `go.py` 只会停一次人行道。
      任务二 / 任务三 都要**绕两圈**、每圈各过一次人行道，
      第二圈就会漏停 → 按规则加罚 30s。

补丁：当感知回报 crosswalk 变为 False（车离开人行道）时重新"武装"，
      下一圈再经过时才会再停一次。

配合：网页「感知」页把 `cw_lock` 设成 0（不要"一次触发即锁定"），
      因为出厂识别脚本的人行道结果是锁死的，永远不回 False，补丁就永远不会重新武装。

用法（在车端）：
    cd ~/racecar/src/racecar/scripts
    python3 patch_go_multi_lap.py            # 打补丁
    python3 patch_go_multi_lap.py --revert   # 还原（从 .bak）
"""
import argparse
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
GO = os.path.join(HERE, "go.py")
BAK = GO + ".bak"

OLD = """            self.get_logger().warn(
                f'Crosswalk detected: stopping for {self._crosswalk_stop_duration:.1f} s')
        self.update_motion_stop(force=True)"""

NEW = """            self.get_logger().warn(
                f'Crosswalk detected: stopping for {self._crosswalk_stop_duration:.1f} s')
        if not crosswalk and self._crosswalk_handled:
            # --- 多圈补丁：离开人行道后重新武装，下一圈经过才会再停一次 ---
            # 需要感知端在人行道离开后返回 crosswalk=False（网页感知页把 cw_lock 设为 0）
            self._crosswalk_handled = False
            self.get_logger().info('Crosswalk cleared: re-armed for next lap')
        self.update_motion_stop(force=True)"""

MARK = "Crosswalk cleared: re-armed for next lap"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--revert", action="store_true", help="从 go.py.bak 还原")
    args = ap.parse_args()

    if not os.path.isfile(GO):
        print(f"找不到 {GO}")
        return 1

    if args.revert:
        if not os.path.isfile(BAK):
            print("没有备份文件，无法还原")
            return 1
        shutil.copy2(BAK, GO)
        print(f"已还原：{BAK} -> {GO}")
        return 0

    src = open(GO, "r", encoding="utf-8").read()
    if MARK in src:
        print("已经打过补丁了，无需重复")
        return 0
    if OLD not in src:
        print("锚点没匹配上，go.py 可能已被改动过；请人工检查，未做任何修改")
        return 1

    if not os.path.isfile(BAK):
        shutil.copy2(GO, BAK)
        print(f"已备份：{GO} -> {BAK}")

    open(GO, "w", encoding="utf-8").write(src.replace(OLD, NEW, 1))
    print("补丁已写入")

    try:
        with open(GO, "r", encoding="utf-8") as fh:
            compile(fh.read(), GO, "exec")
        print("语法检查通过")
    except SyntaxError as exc:
        shutil.copy2(BAK, GO)
        print(f"语法检查失败，已回滚：{exc}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
