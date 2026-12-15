# EnderV3Ystage-win

**English** | [日本語](README.ja.md)

Standalone Windows build of the Y-Stage Controller GUI: a single `YStageController.exe`
that runs on Windows 10/11 x64 **without installing Python**.

![screenshot](docs/screenshot.png)

It drives a Creality Ender-3 V3 SE converted into a single-axis (Y) depth stage — gantry
and toolhead removed, Y motor and stage left in place — over USB serial (150000 bps,
115200 also accepted). Firmware is not included; the GUI expects the Y-only Marlin build.

## Download and run

1. Grab `YStageController.exe` from [Releases](../../releases/latest).
2. Put it anywhere (e.g. `C:\Tools\YStageController\`) and double-click it.
   No installer, no Python, no admin rights.
3. Select the COM port (COM7 by default), press **接続** (Connect) and use the controls.

Notes:

- First start of a one-file exe takes a few seconds (it unpacks to a temp folder).
- Saved settings live in `%APPDATA%\YStageController\settings.json`, not next to the exe.
- Windows SmartScreen may warn on an unsigned exe: "詳細情報" → "実行".
- `docs/gui.md` describes every control in Japanese.

## Build from source

```powershell
.\build.bat
```

Creates `.venv-build`, installs `pyserial` + `pyinstaller`, and writes
`dist\YStageController.exe`. The same steps run in `.github/workflows/build.yml`
(`windows-latest`); pushing a `v*` tag publishes the exe as a release asset.

Python side:

| Path | Contents |
|---|---|
| `app/ystage/gui.py` | Tkinter UI |
| `app/ystage/robot.py` | Thread-safe G-code sender, streaming, step cycles |
| `app/ystage/serial_link.py` | Serial wrapper with baud auto-detect |
| `tests/` | Fake-printer tests (`python tests\test_robot_fake.py`) |
| `docs/gui.md` | GUI operation guide (Japanese) |

## License

MIT — see `LICENSE`.
