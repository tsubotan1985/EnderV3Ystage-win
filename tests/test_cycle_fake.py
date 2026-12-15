"""ステップ移動（N mm → S秒停止 ×回数）を疑似プリンタで検証。"""
import importlib.util
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))

import serial  # noqa: E402

# 既存の疑似プリンタを再利用
spec = importlib.util.spec_from_file_location(
    "fake", os.path.join(os.path.dirname(__file__), "test_robot_fake.py"))
fake_mod = importlib.util.module_from_spec(spec)
sys.modules["fake"] = fake_mod
spec.loader.exec_module(fake_mod)

from ystage.robot import Robot  # noqa: E402


def main() -> int:
    serial.Serial = fake_mod.FakeSerial
    robot = Robot(log=lambda lv, m: None)
    robot.start()
    robot.connect("COM7", 115200)
    time.sleep(2.0)
    fake = robot._ser
    fake.sent.clear()

    robot.start_cycle(step_mm=5.0, dwell_s=0.25, count=3, direction=+1, speed_mm_s=20)
    time.sleep(2.5)

    moves = [c for c in fake.sent if c.startswith("G1 Y")]
    print("送信:", fake.sent)
    print("移動コマンド数:", len(moves), moves)
    ok = len(moves) == 3 and all(m.startswith("G1 Y5.000") for m in moves)
    ok = ok and "G91" in fake.sent and "G90" in fake.sent
    ok = ok and robot.state.cycle_active is False
    print("RESULT:", "OK" if ok else "NG")
    robot.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
