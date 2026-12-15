"""Y-stage の Tkinter GUI。

* 上: 接続
* 左: 位置・ジョグ・絶対移動
* 右: 連続移動（速度可変）・ステージ設定
* 下: ログとG-codeコンソール

スレッド境界は robot.py が吸収するので、ここは UI 更新だけを担当する。
"""
from __future__ import annotations

import datetime
import json
import os
import queue
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from . import serial_link
from .robot import Robot, State

BAUD_DEFAULT = 150000   # このファームの既定（自動判定も可）
def _settings_path() -> str:
    """設定の保存先。

    exe 版では展開先(一時フォルダ)に書くと消えるので %APPDATA% を使う。
    ソース実行時は従来どおりパッケージ内。
    """
    if getattr(sys, "frozen", False):
        base = os.environ.get("APPDATA") or os.path.expanduser("~")
        return os.path.join(base, "YStageController", "settings.json")
    return os.path.join(os.path.dirname(__file__), "settings.json")


SETTINGS_PATH = _settings_path()
PORT_DEFAULT = "COM7"

# ステージ運用では +Y を「手前」とする（3Dプリンタのベッドでは +Y が「奥」）。
# 逆にしたいときはこの1行を False にするだけ。
PLUS_Y_IS_NEAR = True
SIGN_NEAR = +1 if PLUS_Y_IS_NEAR else -1
SIGN_FAR = -SIGN_NEAR


class StageApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("Y-Stage Controller — Ender-3 V3 SE (奥行き1軸)")
        self.geometry("1180x800")
        self.minsize(1040, 680)

        self._log_q: "queue.Queue[tuple[str, str]]" = queue.Queue()
        self._state_q: "queue.Queue[State]" = queue.Queue()

        self.robot = Robot(log=self._enqueue_log, on_state=self._enqueue_state)
        self.robot.start()

        self.step_mm = tk.DoubleVar(value=1.0)
        self.speed_mm_s = tk.DoubleVar(value=10.0)
        self.goto_mm = tk.StringVar(value="0")
        self.limit_lo = tk.StringVar(value="0")
        self.limit_hi = tk.StringVar(value="300")
        self.steps_per_mm = tk.StringVar(value="80")
        self.accel = tk.StringVar(value="1000")
        self.cycle_step = tk.StringVar(value="10")
        self.cycle_unit = tk.StringVar(value="mm")
        self.cycle_dwell = tk.StringVar(value="5")
        self.cycle_count = tk.StringVar(value="0")
        self.cycle_dir = tk.StringVar(value="手前")
        self.cycle_speed = tk.StringVar(value="10")
        self.cycle_status = tk.StringVar(value="待機")
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value=str(BAUD_DEFAULT))
        self._hold_active = False
        self._lock_stream = False
        self._sign_near = SIGN_NEAR
        self._sign_far = SIGN_FAR
        self._ports: list = []

        self._load_settings()
        self._build_ui()
        self._scan_ports()
        self._bind_keys()
        self.after(60, self._drain_queues)
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self._fit_window()

    def _lbl_near(self) -> str:
        return f"◀  手前 ({'+' if self._sign_near > 0 else '−'}Y)"

    def _lbl_far(self) -> str:
        return f"奥 ({'+' if self._sign_far > 0 else '−'}Y)  ▶"

    def _fit_window(self) -> None:
        """DPIスケーリングに合わせて初期サイズを決める（はみ出し防止）。"""
        self.update_idletasks()
        need_w = self.winfo_reqwidth() + 16
        need_h = self.winfo_reqheight() + 16
        max_w = int(self.winfo_screenwidth() * 0.92)
        max_h = int(self.winfo_screenheight() * 0.92)
        self.geometry(f"{min(need_w, max_w)}x{min(need_h, max_h)}+20+20")

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        root = ttk.Frame(self, padding=8)
        root.pack(fill="both", expand=True)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        self._build_connection(root)

        body = ttk.Frame(root)
        body.grid(row=1, column=0, sticky="nsew", pady=(8, 0))
        body.columnconfigure(0, weight=3, uniform="col")
        body.columnconfigure(1, weight=4, uniform="col")
        body.rowconfigure(0, weight=1)

        left = ttk.Frame(body)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        right = ttk.Frame(body)
        right.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        self._build_position(left)
        self._build_jog(left)
        self._build_stream(right)
        self._build_cycle(right)
        self._build_settings(right)
        self._build_log(root)

    def _build_connection(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="接続")
        box.grid(row=0, column=0, sticky="ew")

        ttk.Label(box, text="ポート").pack(side="left", padx=(10, 4), pady=6)
        self.port_cb = ttk.Combobox(box, textvariable=self.port_var, width=32, state="readonly")
        self.port_cb.pack(side="left", pady=6)
        ttk.Button(box, text="再スキャン", command=self._scan_ports).pack(side="left", padx=6)

        ttk.Label(box, text="baud").pack(side="left", padx=(14, 4))
        ttk.Combobox(box, textvariable=self.baud_var, width=7, state="readonly",
                     values=["150000", "115200", "250000", "自動"]).pack(side="left")

        self.btn_connect = ttk.Button(box, text="接続", command=self._toggle_connect)
        self.btn_connect.pack(side="left", padx=10)

        self.conn_label = ttk.Label(box, text="未接続", foreground="#a00")
        self.conn_label.pack(side="left")

        ttk.Button(box, text="緊急停止 (M410)", command=self._estop).pack(side="right", padx=10)

    def _build_position(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="位置")
        box.pack(fill="x")

        self.pos_var = tk.StringVar(value="---.--- mm")
        ttk.Label(box, textvariable=self.pos_var, font=("Consolas", 28, "bold")).pack(
            anchor="w", padx=12, pady=(8, 0))
        self.homed_var = tk.StringVar(value="未ホーミング")
        ttk.Label(box, textvariable=self.homed_var, foreground="#a60").pack(anchor="w", padx=14)

        self.pos_bar = tk.Canvas(box, height=16, highlightthickness=0, background="#e6e6e6")
        self.pos_bar.pack(fill="x", padx=12, pady=8)
        self.pos_marker = self.pos_bar.create_rectangle(0, 0, 6, 16, fill="#c33", width=0)

        row = ttk.Frame(box)
        row.pack(fill="x", padx=12, pady=(0, 10))
        ttk.Button(row, text="ホーム (G28 Y)", command=self._home_far).pack(side="left")
        ttk.Label(row, text="上限 mm").pack(side="left", padx=(14, 4))
        hi_entry = ttk.Entry(row, textvariable=self.limit_hi, width=7)
        hi_entry.pack(side="left")
        hi_entry.bind("<Return>", lambda e: self._apply_limits())
        hi_entry.bind("<FocusOut>", lambda e: self._apply_limits())

    def _build_jog(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="ジョグ / 絶対移動")
        box.pack(fill="both", expand=True, pady=8)

        steps = ttk.Frame(box)
        steps.pack(fill="x", padx=10, pady=(8, 4))
        ttk.Label(steps, text="移動量").pack(side="left", padx=(0, 8))
        for value in (0.1, 1.0, 5.0, 10.0, 50.0):
            ttk.Radiobutton(steps, text=f"{value:g}", value=value,
                            variable=self.step_mm).pack(side="left", padx=1)

        jog = ttk.Frame(box)
        jog.pack(fill="x", padx=10, pady=4)
        self.btn_minus = ttk.Button(jog, text=self._lbl_near(), width=14)
        self.btn_minus.pack(side="left", expand=True, fill="x", padx=(0, 6))
        self.btn_plus = ttk.Button(jog, text=self._lbl_far(), width=14)
        self.btn_plus.pack(side="left", expand=True, fill="x")
        self.btn_minus.bind("<ButtonPress-1>", lambda e: self._jog(self._sign_near))
        self.btn_plus.bind("<ButtonPress-1>", lambda e: self._jog(self._sign_far))
        ttk.Label(box, text="クリックで1回／押しっぱなしで連続",
                  foreground="#666").pack(anchor="w", padx=12)

        home_far = ttk.Frame(box)
        home_far.pack(fill="x", padx=10, pady=(6, 0))
        ttk.Button(home_far, text="⌂ ホーム（奥のリミットまで戻る）",
                   command=self._home_far).pack(fill="x")

        goto = ttk.Frame(box)
        goto.pack(fill="x", padx=10, pady=(6, 10))
        ttk.Label(goto, text="絶対位置").pack(side="left")
        ttk.Entry(goto, textvariable=self.goto_mm, width=10).pack(side="left", padx=8)
        ttk.Label(goto, text="mm").pack(side="left")
        ttk.Button(goto, text="移動", command=self._goto).pack(side="left", padx=8)

        keys = ttk.Frame(box)
        keys.pack(fill="x", padx=10, pady=(0, 10))
        ttk.Label(keys, text="PageUp/PageDown: ジョグ   Space: 連続ON/OFF   Esc: 停止",
                  foreground="#666").pack(anchor="w")

    def _build_stream(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="連続移動（速度可変）")
        box.pack(fill="x")

        top = ttk.Frame(box)
        top.pack(fill="x", padx=10, pady=(10, 2))
        ttk.Label(top, text="速度").pack(side="left")
        self.speed_label = ttk.Label(top, text="10.0", font=("Consolas", 16, "bold"), width=6)
        self.speed_label.pack(side="left", padx=6)
        ttk.Label(top, text="mm/s").pack(side="left", padx=(0, 12))
        ttk.Entry(top, textvariable=self.speed_mm_s, width=7).pack(side="left")
        ttk.Button(top, text="適用", command=self._apply_speed).pack(side="left", padx=6)

        self.speed_scale = tk.Scale(box, from_=0.1, to=100.0, resolution=0.1,
                                    orient="horizontal", variable=self.speed_mm_s,
                                    command=self._on_speed_scale, showvalue=False)
        self.speed_scale.pack(fill="x", padx=14)

        run = ttk.Frame(box)
        run.pack(fill="x", padx=10, pady=(6, 4))
        self.btn_rev = ttk.Button(run, text=self._lbl_near(), width=14)
        self.btn_rev.pack(side="left", expand=True, fill="x", padx=(0, 6))
        self.btn_fwd = ttk.Button(run, text=self._lbl_far(), width=14)
        self.btn_fwd.pack(side="left", expand=True, fill="x")
        self.btn_rev.bind("<ButtonPress-1>", lambda e: self._start_stream(self._sign_near, hold=True))
        self.btn_fwd.bind("<ButtonPress-1>", lambda e: self._start_stream(self._sign_far, hold=True))
        for btn in (self.btn_rev, self.btn_fwd):
            btn.bind("<ButtonRelease-1>", lambda e: self._release_hold())

        ctl = ttk.Frame(box)
        ctl.pack(fill="x", padx=10, pady=(0, 4))
        self.btn_lock = ttk.Button(ctl, text="連続 ON（ロック）", command=self._toggle_lock)
        self.btn_lock.pack(side="left", expand=True, fill="x", padx=(0, 6))
        ttk.Button(ctl, text="停止", width=10, command=self._stop_stream).pack(side="left")

        ttk.Label(box, text="押しっぱなしで移動。ロック中も速度は即反映。",
                  foreground="#666").pack(anchor="w", padx=12, pady=(0, 10))

    def _build_cycle(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="ステップ移動（N mm 動く → S 秒停止 を繰り返す）")
        box.pack(fill="x", pady=8)

        grid = ttk.Frame(box)
        grid.pack(fill="x", padx=10, pady=(8, 2))

        ttk.Label(grid, text="移動量").grid(row=0, column=0, sticky="w")
        ttk.Entry(grid, textvariable=self.cycle_step, width=8).grid(row=0, column=1, padx=4)
        ttk.Combobox(grid, textvariable=self.cycle_unit, width=7, state="readonly",
                     values=["mm", "ステップ"]).grid(row=0, column=2)

        ttk.Label(grid, text="停止 s").grid(row=0, column=3, padx=(12, 0), sticky="w")
        ttk.Entry(grid, textvariable=self.cycle_dwell, width=7).grid(row=0, column=4, padx=4)

        ttk.Label(grid, text="回数").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(grid, textvariable=self.cycle_count, width=8).grid(row=1, column=1, padx=4, pady=(6, 0))
        ttk.Label(grid, text="0=無限", foreground="#666").grid(row=1, column=2, sticky="w", pady=(6, 0))

        ttk.Label(grid, text="方向").grid(row=1, column=3, padx=(12, 0), sticky="w", pady=(6, 0))
        ttk.Combobox(grid, textvariable=self.cycle_dir, width=7, state="readonly",
                     values=["手前", "奥"]).grid(row=1, column=4, padx=4, pady=(6, 0))

        ttk.Label(grid, text="速度 mm/s").grid(row=2, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(grid, textvariable=self.cycle_speed, width=8).grid(row=2, column=1, padx=4, pady=(6, 0))

        ctl = ttk.Frame(box)
        ctl.pack(fill="x", padx=10, pady=6)
        ttk.Button(ctl, text="開始", command=self._start_cycle).pack(side="left", expand=True,
                                                                     fill="x", padx=(0, 6))
        ttk.Button(ctl, text="停止", width=10, command=self._stop_cycle).pack(side="left")
        ttk.Label(box, textvariable=self.cycle_status, foreground="#0a5").pack(anchor="w", padx=12, pady=(0, 8))

    def _build_settings(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="ステージ設定（M500で保存）")
        box.pack(fill="both", expand=True, pady=8)

        grid = ttk.Frame(box)
        grid.pack(fill="x", padx=10, pady=8)
        grid.columnconfigure(1, weight=1)

        ttk.Label(grid, text="steps/mm").grid(row=0, column=0, sticky="w", pady=3)
        ttk.Entry(grid, textvariable=self.steps_per_mm, width=9).grid(row=0, column=1, sticky="w", padx=6)
        ttk.Button(grid, text="適用 (M92)", command=self._apply_steps).grid(row=0, column=2, sticky="e")

        ttk.Label(grid, text="加速度 mm/s²").grid(row=1, column=0, sticky="w", pady=3)
        ttk.Entry(grid, textvariable=self.accel, width=9).grid(row=1, column=1, sticky="w", padx=6)
        ttk.Button(grid, text="適用 (M201)", command=self._apply_accel).grid(row=1, column=2, sticky="e")

        ttk.Label(grid, text="アプリ内リミット mm").grid(row=2, column=0, sticky="w", pady=3)
        lo_hi = ttk.Frame(grid)
        lo_hi.grid(row=2, column=1, sticky="w", padx=6)
        ttk.Entry(lo_hi, textvariable=self.limit_lo, width=6).pack(side="left")
        ttk.Label(lo_hi, text="〜").pack(side="left", padx=4)
        ttk.Entry(lo_hi, textvariable=self.limit_hi, width=6).pack(side="left")
        ttk.Button(grid, text="適用", command=self._apply_limits).grid(row=2, column=2, sticky="e")
        ttk.Button(grid, text="現在位置を上限に設定", command=self._teach_max).grid(
            row=3, column=0, columnspan=3, sticky="w", pady=(6, 0))

        ttk.Button(box, text="SDカード用G-codeを書き出す…",
                   command=self._export_sd_gcode).pack(anchor="w", padx=10, pady=(0, 10))

    def _build_log(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="ログ")
        box.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        inner = ttk.Frame(box)
        inner.pack(fill="both", expand=True, padx=6, pady=6)
        self.log_text = tk.Text(inner, height=8, wrap="none", font=("Consolas", 9))
        sb = ttk.Scrollbar(inner, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=sb.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        sb.pack(side="left", fill="y", padx=(0, 6))
        for tag, color in (("tx", "#1a5fb4"), ("rx", "#444"), ("warn", "#b06"), ("error", "#c00")):
            self.log_text.tag_configure(tag, foreground=color)

        row = ttk.Frame(box)
        row.pack(fill="x", padx=6, pady=(0, 6))
        self.cmd_var = tk.StringVar()
        ttk.Entry(row, textvariable=self.cmd_var).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="送信", command=self._send_console).pack(side="left", padx=6)

    # ------------------------------------------------------------- 操作
    def _home(self) -> None:
        if messagebox.askyesno("ホーミング",
                               "Y軸をホーミングします（Yエンドストップまで移動）。\n"
                               "ステージの可動範囲に障害物がないことを確認してください。",
                               icon="warning"):
            self.robot.home()

    def _home_far(self) -> None:
        """Y軸をリミットスイッチ（奥端）まで戻して原点にする。"""
        if messagebox.askyesno(
                "ホーム（奥のリミットまで）",
                "Y軸をリミットスイッチに当たるまで動かします。\n"
                "ステージの可動範囲に障害物がないことを確認してください。",
                icon="warning"):
            self.robot.home()

    def _jog(self, sign: int) -> None:
        self.robot.jog(sign * self.step_mm.get())

    def _goto(self) -> None:
        try:
            y = float(self.goto_mm.get())
        except ValueError:
            messagebox.showwarning("入力エラー", "数値を入れてください")
            return
        self.robot.goto(y)

    def _start_stream(self, sign: int, hold: bool) -> None:
        self._hold_active = hold
        self.robot.update_speed(self.speed_mm_s.get())
        self.robot.start_stream(sign, self.speed_mm_s.get())

    def _release_hold(self) -> None:
        if self._hold_active:
            self.robot.stop_stream()
            self._hold_active = False

    def _toggle_lock(self) -> None:
        if self._lock_stream:
            self._lock_stream = False
            self.robot.stop_stream()
            self.btn_lock.config(text="連続 ON（ロック）")
        else:
            self._lock_stream = True
            self._start_stream(self._sign_near, hold=False)
            self.btn_lock.config(text="連続 OFF（解除）")

    def _stop_stream(self) -> None:
        self._hold_active = False
        if self._lock_stream:
            self._lock_stream = False
            self.btn_lock.config(text="連続 ON（ロック）")
        self.robot.stop_stream()
        self.robot.emergency_stop()

    def _on_speed_scale(self, _value=None) -> None:
        speed = self.speed_mm_s.get()
        self.speed_label.config(text=f"{speed:.1f}")
        self.robot.update_speed(speed)

    def _apply_speed(self) -> None:
        try:
            self.speed_mm_s.set(float(self.speed_mm_s.get()))
        except Exception:                                  # noqa: BLE001
            messagebox.showwarning("入力エラー", "速度が数値ではありません")
            return
        self._on_speed_scale()

    def _apply_steps(self) -> None:
        try:
            self.robot.set_steps_per_mm(float(self.steps_per_mm.get()))
            self._save_settings()
        except ValueError:
            messagebox.showwarning("入力エラー", "steps/mm が数値ではありません")

    def _apply_accel(self) -> None:
        try:
            self.robot.set_accel(float(self.accel.get()))
            self._save_settings()
        except ValueError:
            messagebox.showwarning("入力エラー", "加速度が数値ではありません")

    def _apply_limits(self) -> None:
        try:
            lo, hi = float(self.limit_lo.get()), float(self.limit_hi.get())
        except ValueError:
            messagebox.showwarning("入力エラー", "範囲が数値ではありません")
            return
        self.robot.set_limits(lo, hi)
        self._save_settings()

    def _start_cycle(self) -> None:
        try:
            step = float(self.cycle_step.get())
            dwell = float(self.cycle_dwell.get())
            count = int(float(self.cycle_count.get()))
            speed = float(self.cycle_speed.get())
        except ValueError:
            messagebox.showwarning("入力エラー", "移動量・停止時間・回数・速度は数値で入力してください")
            return
        if self.cycle_unit.get() == "ステップ":
            try:
                spm = float(self.steps_per_mm.get())
            except ValueError:
                spm = 80.0
            step = step / spm if spm > 0 else step
        if step <= 0:
            messagebox.showwarning("入力エラー", "移動量は0より大きくしてください")
            return
        direction = self._sign_near if self.cycle_dir.get() == "手前" else self._sign_far
        self.robot.update_speed(speed)
        self.robot.start_cycle(step, dwell, count, direction, speed)

    def _stop_cycle(self) -> None:
        self.robot.stop_cycle()
        self.robot.emergency_stop()

    def _load_settings(self) -> None:
        try:
            with open(SETTINGS_PATH, encoding="utf-8") as fh:
                d = json.load(fh)
        except Exception:                                  # noqa: BLE001
            return
        self.limit_lo.set(str(d.get("limit_lo", self.limit_lo.get())))
        self.limit_hi.set(str(d.get("limit_hi", self.limit_hi.get())))
        self.steps_per_mm.set(str(d.get("steps_per_mm", self.steps_per_mm.get())))
        self.accel.set(str(d.get("accel", self.accel.get())))
        self.speed_mm_s.set(float(d.get("speed", self.speed_mm_s.get())))
        self.robot.state.limits = (float(self.limit_lo.get()), float(self.limit_hi.get()))
        try:
            self.robot.state.steps_per_mm = float(self.steps_per_mm.get())
        except ValueError:
            pass

    def _save_settings(self) -> None:
        try:
            os.makedirs(os.path.dirname(SETTINGS_PATH), exist_ok=True)
            with open(SETTINGS_PATH, "w", encoding="utf-8") as fh:
                json.dump({
                    "limit_lo": float(self.limit_lo.get()),
                    "limit_hi": float(self.limit_hi.get()),
                    "steps_per_mm": float(self.steps_per_mm.get()),
                    "accel": float(self.accel.get()),
                    "speed": float(self.speed_mm_s.get()),
                }, fh, ensure_ascii=False, indent=2)
        except Exception as exc:                           # noqa: BLE001
            self.log_text.insert("end", f"!! 設定保存に失敗: {exc}\n", "warn")

    def _teach_max(self) -> None:
        """いまの位置を上限として記録する（実測ティーチング）。"""
        y = self.robot.state.y
        if not self.robot.state.connected:
            messagebox.showwarning("未接続", "接続してから実行してください")
            return
        if not messagebox.askyesno("上限の設定", f"現在位置 Y={y:.2f} mm を上限にしますか？"):
            return
        self.limit_hi.set(f"{y:.2f}")
        self._apply_limits()

    def _estop(self) -> None:
        self._hold_active = False
        if self._lock_stream:
            self._lock_stream = False
            self.btn_lock.config(text="連続 ON（ロック）")
        self.robot.emergency_stop()

    def _send_console(self) -> None:
        text = self.cmd_var.get().strip()
        if not text:
            return
        self.robot.send(text.replace("\\n", "\n"))
        self.cmd_var.set("")

    # ------------------------------------------------------------- 接続
    def _scan_ports(self) -> None:
        self._ports = serial_link.list_ports()
        labels = [p.label for p in self._ports] or ["（ポートなし）"]
        self.port_cb["values"] = labels
        default = serial_link.pick_default(self._ports, PORT_DEFAULT)
        self.port_var.set(labels[0])
        for p in self._ports:
            if p.device == default:
                self.port_var.set(p.label)
                break

    def _current_port(self) -> str:
        label = self.port_var.get()
        return label.split()[0] if label else PORT_DEFAULT

    def _toggle_connect(self) -> None:
        if self.robot.state.connected:
            self.robot.disconnect()
            self.btn_connect.config(text="接続")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            baud = 0          # 「自動」= 150000→115200→250000 を試す
        self.robot.connect(self._current_port(), baud)
        self.btn_connect.config(text="切断")

    def _bind_keys(self) -> None:
        self.bind("<Prior>", lambda e: self._jog(self._sign_near))
        self.bind("<Next>", lambda e: self._jog(self._sign_far))
        self.bind("<Escape>", lambda e: self._stop_stream())
        self.bind("<space>", lambda e: self._toggle_lock())

    # ------------------------------------------------------------- 更新
    def _enqueue_log(self, level: str, msg: str) -> None:
        self._log_q.put((level, msg))

    def _enqueue_state(self, st: State) -> None:
        self._state_q.put(st)

    def _drain_queues(self) -> None:
        try:
            while True:
                level, msg = self._log_q.get_nowait()
                stamp = datetime.datetime.now().strftime("%H:%M:%S")
                prefix = {"tx": ">>", "rx": "<<", "warn": "!!", "error": "XX"}.get(level, "  ")
                self.log_text.insert("end", f"[{stamp}] {prefix} {msg}\n", level)
                self.log_text.see("end")
        except queue.Empty:
            pass
        st = None
        try:
            while True:
                st = self._state_q.get_nowait()
        except queue.Empty:
            pass
        if st is not None:
            self._apply_state(st)
        self.after(60, self._drain_queues)

    def _apply_state(self, st: State) -> None:
        self.pos_var.set(f"{st.y:9.3f} mm")
        self.homed_var.set("ホーミング済み" if st.homed else "未ホーミング")
        self.conn_label.config(text=f"接続中 {st.port}" if st.connected else "未接続",
                               foreground="#070" if st.connected else "#a00")
        self.speed_label.config(text=f"{st.speed:.1f}")
        if st.cycle_active:
            total = st.cycle_total if st.cycle_total else "∞"
            phase = "停止中" if st.cycle_phase == "dwell" else "移動中"
            self.cycle_status.set(f"実行中 {st.cycle_done}/{total}（{phase}）")
        elif st.cycle_done:
            self.cycle_status.set(f"終了 {st.cycle_done} 回")
        lo, hi = st.limits
        span = max(1e-6, hi - lo)
        width = max(10, self.pos_bar.winfo_width())
        x = (st.y - lo) / span * width
        x = max(0, min(width - 6, x))
        self.pos_bar.coords(self.pos_marker, x, 0, x + 6, 16)
        if st.last_error and st.last_error != getattr(self, "_last_error", ""):
            self._last_error = st.last_error
            self.log_text.insert("end", f"!! {st.last_error}\n", "error")
            self.log_text.see("end")

    # ------------------------------------------------------------- 出力
    def _export_sd_gcode(self) -> None:
        path = filedialog.asksaveasfilename(
            title="SDカード用ステージG-code",
            defaultextension=".gcode",
            initialfile="YSTAGE_CONT.gcode",
            filetypes=[("G-code", "*.gcode"), ("すべて", "*.*")])
        if not path:
            return
        try:
            speed = float(self.speed_mm_s.get())
            hi = float(self.limit_hi.get())
        except ValueError:
            messagebox.showwarning("入力エラー", "速度・上限が数値ではありません")
            return
        chunk = 5.0
        n = max(1, int(hi / chunk))
        lines = ["; Y-STAGE continuous move",
                 "; 液晶で印刷 → Tune → Speed で速度可変（M220）",
                 "; 停止は液晶の Stop / Pause",
                 "G21", "G90", "M83", "M220 S100", "G92 Y0", "G91",
                 f"G1 F{speed * 60:.0f}"]
        lines += [f"G1 Y{chunk:.1f}"] * n
        lines += ["G90", "G92 Y0", "M84"]
        with open(path, "w", encoding="ascii", newline="\n") as fh:
            fh.write("\n".join(lines) + "\n")
        messagebox.showinfo("書き出し完了",
                            f"{path}\n{n} ステップ（{hi:.0f} mm）を書き出しました。")

    def _on_close(self) -> None:
        try:
            self.robot.stop_stream()
            self.robot.shutdown()
        finally:
            self.destroy()


def main() -> None:
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:                                      # noqa: BLE001
        pass
    StageApp().mainloop()
