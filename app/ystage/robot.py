"""Y軸ステージの制御コア（1本のワーカースレッドがシリアルを占有する）。

設計方針
--------
* シリアルに触るのはワーカースレッドだけ。GUI からは「命令を積む」だけにする。
  こうすると、連続移動中でも停止・速度変更が競合せずに効く。
* 連続移動は小さな相対移動(G1)を送り続ける方式。Marlin は 16 ブロック先読みするので
  見た目は滑らかな連続移動になり、速度は次のチャンクから反映される。
  （Marlin の M220 は生成済みブロックには効かないため、この方式を採る）
"""
from __future__ import annotations

import queue
import re
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

import serial

POS_RE = re.compile(r"X:(-?\d+\.?\d*)\s+Y:(-?\d+\.?\d*)\s+Z:(-?\d+\.?\d*)")


@dataclass
class State:
    connected: bool = False
    port: str = ""
    y: float = 0.0
    homed: bool = False
    moving: bool = False
    streaming: bool = False
    speed: float = 10.0            # mm/s
    limits: tuple[float, float] = (0.0, 300.0)
    steps_per_mm: float = 80.0
    last_error: str = ""
    cycle_active: bool = False
    cycle_done: int = 0
    cycle_total: int = 0
    cycle_phase: str = ""          # "move" | "dwell"
    extra: dict = field(default_factory=dict)


class RobotError(RuntimeError):
    pass


class Robot:
    """Y軸だけを動かす前提のコントローラ。"""

    def __init__(self, log: Optional[Callable[[str, str], None]] = None,
                 on_state: Optional[Callable[[State], None]] = None):
        self._log = log or (lambda level, msg: None)
        self._on_state = on_state or (lambda st: None)
        self.state = State()
        self._ser: Optional[serial.Serial] = None
        self._q: "queue.Queue[tuple]" = queue.Queue()
        self._stop_evt = threading.Event()
        self._worker: Optional[threading.Thread] = None
        self._lock = threading.Lock()

        # 連続移動の制御値（ワーカーが毎チャンク読む）
        self._stream_dir = 0
        self._stream_speed = 10.0
        self._chunk_s = 0.04          # 1チャンク 40ms ぶん
        self._cycle: dict | None = None
        self._stream_g91 = False     # 連続移動中は相対モードにしてある
        self._dirty = True           # 受信バッファに古い応答が残っている可能性
        self._poll_interval = 0.5
        self._last_poll = 0.0
        self._idle_hold = True        # 停止時にステッパを通電したままにする

    # ------------------------------------------------------------------ 公開
    def start(self) -> None:
        if self._worker and self._worker.is_alive():
            return
        self._stop_evt.clear()
        self._worker = threading.Thread(target=self._run, name="ystage-worker", daemon=True)
        self._worker.start()

    def shutdown(self) -> None:
        self._stop_evt.set()
        if self._worker:
            self._worker.join(1.0)
        self._close_serial()

    def connect(self, port: str, baud: int = 115200) -> None:
        self._q.put(("connect", (port, baud), None))

    def disconnect(self) -> None:
        self._q.put(("disconnect", (), None))

    def send(self, command: str, callback=None) -> None:
        self._q.put(("cmd", (command,), callback))

    def home(self) -> None:
        self.send("G28 Y")

    def jog(self, delta: float, speed: float | None = None) -> None:
        spd = speed or self.state.speed
        lo, hi = self.state.limits
        target = self.state.y + delta
        delta = self._clamp_delta(delta, target, lo, hi)
        if abs(delta) < 1e-6:
            self._log("warn", f"移動量0（可動範囲 {lo:.2f}〜{hi:.2f} mm の端）")
            return
        self.send(f"G91\nG1 Y{delta:.3f} F{spd * 60:.0f}\nG90")

    def _clamp_delta(self, delta: float, target: float, lo: float, hi: float) -> float:
        """範囲外に出る分を削る。戻り値は実際に動かす量。"""
        if target > hi:
            delta = hi - self.state.y
            self._log("warn", f"上限 {hi:.2f}mm で制限")
        elif target < lo:
            delta = lo - self.state.y
            self._log("warn", f"下限 {lo:.2f}mm で制限")
        return delta

    def goto(self, y: float, speed: float | None = None) -> None:
        spd = speed or self.state.speed
        lo, hi = self.state.limits
        if y > hi or y < lo:
            clamped = min(max(y, lo), hi)
            self._log("warn", f"目標 {y:.2f}mm は範囲外 → {clamped:.2f}mm に制限")
            y = clamped
        self.send(f"G90\nG1 Y{y:.3f} F{spd * 60:.0f}")

    def start_stream(self, direction: int, speed: float) -> None:
        self._stream_dir = 1 if direction >= 0 else -1
        self._stream_speed = max(0.05, float(speed))
        self.state.streaming = True
        self._notify()

    def update_speed(self, speed: float) -> None:
        self._stream_speed = max(0.05, float(speed))
        self.state.speed = self._stream_speed
        self._notify()

    def stop_stream(self) -> None:
        self._stream_dir = 0
        self.state.streaming = False
        self._notify()

    def start_cycle(self, step_mm: float, dwell_s: float, count: int,
                    direction: int, speed_mm_s: float) -> None:
        """step_mm 動く → dwell_s 停止 を count 回繰り返す（count=0 で無限）。"""
        self._cycle = {
            "active": True,
            "step": abs(float(step_mm)),
            "dwell": max(0.0, float(dwell_s)),
            "total": max(0, int(count)),
            "dir": 1 if direction >= 0 else -1,
            "speed": float(speed_mm_s),
            "done": 0,
            "phase": "move",
            "until": 0.0,
            "g91": False,
        }
        self.state.cycle_active = True
        self.state.cycle_done = 0
        self.state.cycle_total = self._cycle["total"]
        self.state.cycle_phase = "move"
        self._notify()
        self._log("info", f"ステップ移動 開始: {self._cycle['step']:g}mm / 停止{self._cycle['dwell']:g}s"
                          f" / {('無限' if self._cycle['total']==0 else str(self._cycle['total'])+'回')}")

    def stop_cycle(self, reason: str = "停止") -> None:
        if self._cycle and self._cycle.get("active"):
            self._cycle["active"] = False
            self._log("info", f"ステップ移動 {reason}（{self.state.cycle_done}回実行）")
        self.state.cycle_active = False
        self.state.cycle_phase = ""
        self._notify()

    def emergency_stop(self) -> None:
        """動きを即停止（M410）。ステッパは保持したまま。"""
        self._stream_dir = 0
        self.state.streaming = False
        self._q.put(("cmd", ("M410",), None))
        self._log("warn", "M410 送信（即時停止）")

    def set_steps_per_mm(self, v: float) -> None:
        self.state.steps_per_mm = float(v)
        self.send(f"M92 Y{v:.4f}\nM500")

    def set_limits(self, lo: float, hi: float) -> None:
        """アプリ側の可動範囲。ファームのソフトリミット(Y 0..STAGE_STROKE_MM)は
        コンパイル時定数なので変えられない（M211は表示と有効/無効のみ）。"""
        self.state.limits = (float(lo), float(hi))
        self._log("info", f"アプリ内リミット {lo:.2f}〜{hi:.2f} mm（ファーム側は再ビルドで変更）")
        self._notify()

    def set_max_feedrate(self, mm_s: float) -> None:
        self.send(f"M203 Y{mm_s:.1f}\nM500")

    def set_accel(self, mm_s2: float) -> None:
        self.send(f"M201 Y{mm_s2:.0f}\nM500")

    def save(self) -> None:
        self.send("M500")

    def load(self) -> None:
        self.send("M501")

    # ------------------------------------------------------------- ワーカー側
    def _run(self) -> None:
        while not self._stop_evt.is_set():
            try:
                kind, args, cb = self._q.get(timeout=0.01)
            except queue.Empty:
                self._background()
                continue
            try:
                if kind == "connect":
                    self._do_connect(*args)
                elif kind == "disconnect":
                    self._do_disconnect()
                elif kind == "cmd":
                    self._do_cmd(args[0], cb)
            except Exception as exc:                      # noqa: BLE001
                self._log("error", f"{kind}: {exc}")
                self.state.last_error = str(exc)
                self._notify()

    def _background(self) -> None:
        if not (self._ser and self._ser.is_open):
            return
        if self._stream_dir:
            self._stream_step()
            return
        if self._stream_g91:
            try:
                self._send("G90", timeout=3.0, quiet=True)
                self._send("M400", timeout=30.0, quiet=True)
                self._send("M114", timeout=2.0)
            except Exception:                                 # noqa: BLE001
                pass
            self._stream_g91 = False
            return
        if self._cycle and self._cycle.get("active"):
            self._cycle_step()
            return
        now = time.time()
        if now - self._last_poll >= self._poll_interval:
            self._last_poll = now
            try:
                self._send("M114", timeout=1.5)
            except Exception as exc:                       # noqa: BLE001
                self._log("warn", f"位置取得に失敗: {exc}")

    def _stream_step(self) -> None:
        speed = self._stream_speed
        step = max(0.2, min(20.0, speed * self._chunk_s))
        target = self.state.y + self._stream_dir * step
        lo, hi = self.state.limits
        if not (lo <= target <= hi):
            self._log("warn", f"ストローク端に到達 ({target:.2f} mm) — 停止")
            self._stream_dir = 0
            self.state.streaming = False
            self._notify()
            return
        cmd = f"G1 Y{self._stream_dir * step:.3f} F{speed * 60:.0f}"
        try:
            if not self._stream_g91:
                # 相対モードにしないと G1 Y0.8 が「Y=0.8へ移動」になり向きが逆になる
                self._send("G91", timeout=3.0)
                self._stream_g91 = True
            self._send(cmd, timeout=2.0)
            self.state.y = target
        except Exception as exc:                            # noqa: BLE001
            self._log("error", f"連続移動が止まりました: {exc}")
            self._stream_dir = 0
            self.state.streaming = False
        self._notify()

    def _cycle_step(self) -> None:
        c = self._cycle
        if not c:
            return
        now = time.time()
        if c["phase"] == "dwell":
            if now < c["until"]:
                return
            if c["total"] and c["done"] >= c["total"]:
                self._finish_cycle("完了")   # 最後の移動のあとも停止時間を待ってから終了
                return
            c["phase"] = "move"
            self.state.cycle_phase = "move"
            self._notify()

        delta = c["dir"] * c["step"]
        target = self.state.y + delta
        lo, hi = self.state.limits
        if not (lo <= target <= hi):
            # 範囲を超える回は実行しない（絶対に超えない）
            self._log("warn", f"ステップ移動: 次の目標 {target:.2f}mm が範囲 "
                              f"{lo:.2f}〜{hi:.2f}mm を超えるため停止")
            self._finish_cycle("範囲端で停止")
            return
        try:
            if not c["g91"]:
                self._send("G91", timeout=3.0)
                c["g91"] = True
            self._send(f"G1 Y{delta:.3f} F{c['speed'] * 60:.0f}", timeout=10.0)
            # 実際に動き終わってから停止時間を数える（指令完了=okで数えると移動時間が食い込む）
            move_timeout = max(10.0, abs(delta) / max(0.1, c["speed"]) * 4 + 10)
            self._send("M400", timeout=move_timeout, quiet=True)
        except Exception as exc:                              # noqa: BLE001
            self._log("error", f"ステップ移動が止まりました: {exc}")
            self._finish_cycle("エラー停止")
            return
        self.state.y = target
        c["done"] += 1
        self.state.cycle_done = c["done"]
        c["phase"] = "dwell"
        c["until"] = time.time() + c["dwell"]
        self.state.cycle_phase = "dwell"
        self._notify()

    def _finish_cycle(self, reason: str = "完了") -> None:
        if self._cycle and self._cycle.get("g91"):
            try:
                self._send("G90", timeout=3.0, quiet=True)
            except Exception:                                 # noqa: BLE001
                pass
        if self._cycle:
            self._cycle["active"] = False
        self.state.cycle_active = False
        self.state.cycle_phase = ""
        self._log("info", f"ステップ移動 {reason}（{self.state.cycle_done}回）")
        self._send("M400", timeout=30.0, quiet=True)
        self._send("M114", timeout=2.0)
        self._notify()

    def _do_connect(self, port: str, baud: int) -> None:
        self._close_serial()
        # baud=0 なら自動判定（このファームは 150000 が既定）
        candidates = [baud] if baud else [150000, 115200, 250000]
        last_err = None
        for b in candidates:
            try:
                self._log("info", f"{port} を {b} bps で開きます…")
                ser = serial.Serial(port, b, timeout=0.2, write_timeout=2.0)
                time.sleep(1.2)               # ボードのリセット待ち
                ser.reset_input_buffer()
                self._ser = ser
                self._dirty = True
                lines = self._send("M115", timeout=2.5, quiet=True)
                if any("ok" in l.lower() for l in lines) or any("FIRMWARE" in l for l in lines):
                    self._log("info", f"{b} bps で応答あり")
                    baud = b
                    break
            except Exception as exc:                          # noqa: BLE001
                last_err = exc
            self._close_serial()
        else:
            raise RobotError(f"応答がありません（baud自動判定失敗）: {last_err}")
        ser = self._ser
        self.state.connected = True
        self.state.port = port
        self._notify()
        try:
            lines = self._send("M115", timeout=3.0)
            fw = next((l for l in lines if "FIRMWARE_NAME" in l), "")
            self._log("info", f"接続OK: {fw[:120] or '(M115応答なし)'}")
            self._refresh_from_printer()
        except Exception as exc:                            # noqa: BLE001
            self._log("warn", f"接続はしたが応答がありません: {exc}")
            self._log("warn", "液晶にエラーが出ていないか確認してください（busy のままなら応答しません）")

    def _refresh_from_printer(self) -> None:
        """現在位置・ホーミング状態を読む。"""
        self._send("M114", timeout=2.0)
        self._send("M211", timeout=2.0, quiet=True)

    def _do_disconnect(self) -> None:
        if self._ser and self._ser.is_open:
            self._send("M400", timeout=2.0, quiet=True)
        self._close_serial()
        self.state.connected = False
        self.state.streaming = False
        self.state.homed = False
        self._notify()
        self._log("info", "切断しました")

    def _do_cmd(self, block: str, cb) -> None:
        moved = False
        for line in [l.strip() for l in block.splitlines() if l.strip()]:
            if line.startswith("G28"):
                self.state.homed = True
            if line.startswith(("G0", "G1", "G28", "G4")):
                moved = True
                self.state.moving = True
                self._notify()
            lines = self._send(line, timeout=10.0)
            if cb:
                try:
                    cb(lines)
                except Exception:                          # noqa: BLE001
                    pass
        if moved:
            # 動作完了を待ってから座標を読み直す（ブロック単位で1回だけ）
            self._send("M400", timeout=60.0, quiet=True)
            self._send("M114", timeout=2.0)
        self.state.moving = False
        self._notify()

    # ------------------------------------------------------------- 低レベル
    def _send(self, command: str, timeout: float = 5.0, quiet: bool = False) -> list[str]:
        if not (self._ser and self._ser.is_open):
            raise RobotError("シリアル未接続")
        with self._lock:
            if self._dirty:
                self._drain_input()      # 取り残し(古いok)を捨てる
                self._dirty = False
            self._log("tx", command)
            self._ser.write((command + "\n").encode())
            self._ser.flush()
            deadline = time.time() + timeout
            lines: list[str] = []
            busy_count = 0
            while time.time() < deadline:
                raw = self._ser.readline()
                if not raw:
                    continue
                # この機種は液晶(DWIN)の通信が同じ線に混ざる。表示可能文字だけ残す
                raw_text = raw.decode("utf-8", "replace")
                text = "".join(ch for ch in raw_text if 32 <= ord(ch) < 127).strip()
                if not text:
                    continue
                lines.append(text)
                if text.startswith("echo:busy"):
                    busy_count += 1
                    continue
                if not quiet:
                    self._log("rx", text)
                self._absorb(text)
                low = text.lower()
                if low.startswith("ok"):
                    return lines
                if "unknown command" in low:
                    raise RobotError(f"未対応コマンド: {command}")
                if text.startswith("!!") or low.startswith("error:") or "halted" in low:
                    raise RobotError(text)
            self._dirty = True
            if busy_count:
                raise RobotError(f"応答なし（busy×{busy_count}）: {command}")
            raise RobotError(f"応答タイムアウト: {command}")

    def _drain_input(self, settle: float = 0.03, max_wait: float = 0.4) -> None:
        """送信前に受信バッファを空にする。古い'ok'を新しい応答と誤認しないため。"""
        if not (self._ser and self._ser.is_open):
            return
        t_end = time.time() + max_wait
        last = time.time()
        while time.time() < t_end:
            try:
                n = getattr(self._ser, "in_waiting", 0)
                if n:
                    self._ser.read(n)
                    last = time.time()
                    continue
            except Exception:                                 # noqa: BLE001
                return
            if time.time() - last > settle:
                return
            time.sleep(0.005)

    def _absorb(self, line: str) -> None:
        """受信行から状態を更新する。"""
        m = POS_RE.search(line)
        if m:
            self.state.y = float(m.group(2))
            self._notify()
            return
        if line.startswith("echo:Home"):
            self.state.homed = True
            self._notify()
        elif "echo:Soft endstops" in line:
            pass
        elif line.startswith("//action:"):
            act = line[len("//action:"):]
            self._log("info", f"action: {act}")
        elif line.startswith("echo:Hardcoded") or "Steps per unit" in line:
            self._log("info", line)

    def _close_serial(self) -> None:
        if self._ser:
            try:
                self._ser.close()
            except Exception:                              # noqa: BLE001
                pass
        self._ser = None

    def _notify(self) -> None:
        try:
            self._on_state(self.state)
        except Exception:                                  # noqa: BLE001
            pass
