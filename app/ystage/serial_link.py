"""シリアルポートの列挙とオープン。

旧プロジェクト(xyzTRACE)の printer/connection.py を踏襲しつつ、
CH340(CH340 = Ender-3 V3 SE の USB-シリアル)を優先的に見つける。
"""
from __future__ import annotations

import time
from dataclasses import dataclass

import serial
import serial.tools.list_ports


@dataclass(frozen=True)
class PortInfo:
    device: str
    description: str
    hwid: str
    kind: str          # "stage" | "ch340" | "unknown"

    @property
    def label(self) -> str:
        if self.kind == "ch340":
            return f"{self.device}  (CH340 / プリンタ候補)"
        return f"{self.device}  ({self.description})"


def list_ports() -> list[PortInfo]:
    ports: list[PortInfo] = []
    for p in serial.tools.list_ports.comports():
        desc = p.description or ""
        kind = "ch340" if "CH340" in desc.upper() else "unknown"
        ports.append(PortInfo(p.device, desc, p.hwid or "", kind))
    # CH340 を先頭に
    ports.sort(key=lambda x: (x.kind != "ch340", x.device))
    return ports


def pick_default(ports: list[PortInfo], preferred: str = "COM7") -> str:
    """既定ポートを決める。preferred があればそれ、無ければ CH340 の先頭。"""
    names = [p.device for p in ports]
    if preferred in names:
        return preferred
    for p in ports:
        if p.kind == "ch340":
            return p.device
    return names[0] if names else preferred


def open_port(device: str, baud: int = 115200, timeout: float = 2.0) -> serial.Serial:
    """ポートを開く。接続時にボードが再起動することがあるので少し待つ。"""
    ser = serial.Serial(device, baud, timeout=0.2, write_timeout=timeout)
    time.sleep(1.5)                 # ボードのリセット待ち
    ser.reset_input_buffer()
    return ser
