# EnderV3Ystage-win

[English](README.md) | **日本語**

Y-Stage Controller の Windows スタンドアロン版です。**Python を入れずに**動く
`YStageController.exe` 1本で配れるようにしたビルド用リポジトリです。

![screenshot](docs/screenshot.png)

Ender-3 V3 SE のガントリーとツールヘッドを外して Y 軸（奥行き）ステージだけにした機体を、
USB シリアル（150000 bps、115200 でも可）で操作します。ファームウェアは含みません。

## ダウンロードと実行

1. [Releases](../../releases/latest) から `YStageController.exe` を取る
2. 好きな場所（例: `C:\Tools\YStageController\`）に置いてダブルクリック
   （インストーラ不要・Python 不要・管理者権限不要）
3. ポートを選んで（既定 COM7）「接続」を押し、そのまま操作

注意:

- onefile exe は起動時に一時フォルダへ展開するので、初回は数秒かかります
- 保存した設定は exe の隣ではなく `%APPDATA%\YStageController\settings.json` に書かれます
- 署名なし exe のため SmartScreen の警告が出ることがあります（「詳細情報」→「実行」）
- 各ボタンの説明は `docs/gui.md`

## ソースからビルド

```powershell
.\build.bat
```

`.venv-build` を作り、`pyserial` と `pyinstaller` を入れて `dist\YStageController.exe` を
出力します。同じ手順を `.github/workflows/build.yml`（`windows-latest`）でも実行し、
`v*` タグを push すると exe が Release に添付されます。

| 場所 | 中身 |
|---|---|
| `app/ystage/gui.py` | Tkinter の画面 |
| `app/ystage/robot.py` | スレッド境界を持つ G-code 送信・連続移動・ステップ移動 |
| `app/ystage/serial_link.py` | シリアル接続（ボーレート自動判定） |
| `tests/` | 疑似プリンタでの試験（`python tests\test_robot_fake.py`） |
| `docs/gui.md` | GUI の操作方法 |

## ライセンス

MIT（`LICENSE` を参照）
