"""疑似プリンタ（Marlinのふりをする偽シリアル）で Robot を検証する。

実機が応答しない状態でも、送るG-codeの順序・連続移動の分割・速度反映・
リミット停止が正しいかをここで確認する。

実行:  .venv/Scripts/python.exe tests/test_robot_fake.py
"""
from __future__ import annotations

import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))

import serial  # noqa: E402

from ystage.robot import Robot  # noqa: E402


class FakeSerial:
    """Marlin の最小エミュレータ。"""

    def __init__(self, *args, **kwargs):
        self.is_open = True
        self.sent: list[str] = []
        self._rx: list[str] = []
        self.y = 0.0

    # --- serial 互換
    def write(self, data: bytes) -> int:
        line = data.decode().strip()
        self.sent.append(line)
        self._handle(line)
        return len(data)

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    def readline(self) -> bytes:
        if self._rx:
            return (self._rx.pop(0) + "\n").encode()
        return b""

    def close(self) -> None:
        self.is_open = False

    # --- 応答
    def _handle(self, line: str) -> None:
        if line == "M115":
            self._rx.append("FIRMWARE_NAME:Marlin 2.1.2 (fake) SOURCE_CODE_URL:https://example")
        elif line == "M114":
            self._rx.append(f"X:0.00 Y:{self.y:.2f} Z:0.00 E:0.00 Count X:0 Y:0 Z:0")
        elif line.startswith("G1"):
            for token in line.split():
                if token.startswith("Y"):
                    try:
                        self.y += float(token[1:])
                    except ValueError:
                        pass
        if line.startswith(("G28", "G1", "G0")):
            self._rx.append("echo:busy: processing")
        self._rx.append("ok")


def capture(robot: Robot, seconds: float) -> None:
    end = time.time() + seconds
    while time.time() < end:
        time.sleep(0.02)


def main() -> int:
    serial.Serial = FakeSerial          # ここで差し替え
    logs: list[str] = []
    robot = Robot(log=lambda lvl, msg: logs.append(f"{lvl}:{msg}"))
    robot.start()
    robot.connect("COM7", 115200)
    capture(robot, 2.2)

    fake: FakeSerial = robot._ser
    assert fake.sent and fake.sent[0] == "M115", fake.sent[:3]
    assert "M114" in fake.sent, fake.sent

    robot.home()
    capture(robot, 0.4)
    assert "G28 Y" in fake.sent, fake.sent[-5:]

    fake.sent.clear()
    robot.jog(5.0, speed=10)
    capture(robot, 0.6)
    assert fake.sent[:3] == ["G91", "G1 Y5.000 F600", "G90"], fake.sent
    assert fake.sent[3:5] == ["M400", "M114"], fake.sent
    assert abs(fake.y - 5.0) < 1e-6, fake.y

    # 連続移動: 20mm/s → 1チャンク0.8mm
    fake.sent.clear()
    robot.start_stream(+1, 20.0)
    capture(robot, 0.5)
    chunks = [c for c in fake.sent if c.startswith("G1 Y")]
    assert chunks, "連続移動のG1が出ていない"
    # 相対モードに入っていること（G91が最初のG1より前）— 無いと絶対移動になり向きが逆になる
    assert "G91" in fake.sent, fake.sent
    assert fake.sent.index("G91") < fake.sent.index(chunks[0]), fake.sent
    assert chunks[0].startswith("G1 Y0.800 F1200"), chunks[0]

    # 速度変更が次のチャンクから効く
    fake.sent.clear()
    robot.update_speed(50.0)
    capture(robot, 0.4)
    chunks = [c for c in fake.sent if c.startswith("G1 Y")]
    assert chunks and chunks[0].startswith("G1 Y2.000 F3000"), chunks[:2]

    # 停止 → M410
    fake.sent.clear()
    robot.stop_stream()
    robot.emergency_stop()
    capture(robot, 0.4)
    assert "M410" in fake.sent, fake.sent

    # リミットで自動停止
    robot.state.y = 299.5
    fake.sent.clear()
    robot.start_stream(+1, 60.0)
    capture(robot, 0.6)
    assert robot.state.streaming is False, "ストローク端で止まっていない"

    robot.shutdown()
    print("OK: すべてのアサーション通過")
    print("送信数:", len(fake.sent), " ログ例:", logs[:3])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
