# Dynamic Tank Level Control Simulator

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![Status](https://img.shields.io/badge/Status-Active-22C55E)
![Platform](https://img.shields.io/badge/Platform-Windows-0078D6?logo=windows&logoColor=white)
![GUI](https://img.shields.io/badge/GUI-Tkinter%20%2B%20Matplotlib-0EA5A5)
![Repo](https://img.shields.io/badge/Repo-Public-2563EB)

English documentation for this project.

For Indonesian documentation, see `README.md`.

## Project Goal

- Simulate tank level dynamics using:
  - `A * dh/dt = Fin - Fout - Dist`
  - `Fout = Cd * sqrt(h)`
- Evaluate multiple PID control variants.
- Observe system response under configurable disturbances.
- Export simulation data for analysis and reporting.

## File Structure

- `tank_pid_single_window_Rev00.py`: initial single-window simulator.
- `tank_pid_single_window_Rev01.py`: layout responsiveness improvements.
- `tank_pid_single_window_Rev02.py`: v3.0 with richer panel/visualization structure.
- `tank_pid_single_window_Rev02a.py`: v3.2 with advanced disturbance, PID metrics, CSV/PNG export.
- `tank_pid_single_window_Rev03.py`: v3.1 branch (CSV export + step/sine disturbance mode).
- `tank_pid_single_window_Rev04.py`: v3.2 branch (PNG export + PID metrics + pulse mode).
- `tank_pid_single_window_Rev05.py`: v3.3 active baseline (PID presets, settling band, JSON export).

## Current Feature Set (Recommended: `Rev05`)

- Single-window GUI with left control panel and right live visualization.
- Real-time plots:
  - `Level h(t)`
  - `Error e(t)`
  - `Fin and Fout`
  - `Disturbance`
- PID models:
  - `Standard`
  - `PI-D`
  - `I-PD`
  - `PID + Filter`
- Disturbance configuration:
  - ON/OFF
  - `step`, `sine`, `pulse`
  - amplitude, frequency, period, duty cycle
- Real-time control metrics:
  - Rise Time
  - Overshoot
  - Settling Time
- Settling band visualization (`SP +/- 2%`) in level plot.
- PID tuning presets:
  - `Conservative`
  - `Balanced`
  - `Aggressive`
- Export options:
  - `CSV` for tabular history
  - `PNG` for plot snapshots
  - `JSON` for full report (parameters + metrics + history)

## Revision Changelog

### Rev00

Focus:

- Initial PID tank simulator implementation in a single window.

Key additions:

- Base dynamic model (`Fin`, `Fout`, level state update).
- Embedded Tkinter + Matplotlib visualization.
- Basic PID and plant parameter controls.

### Rev01

Focus:

- Better layout behavior and resize handling.

Key additions:

- More consistent root layout configuration.
- Improved panel behavior during window resize.

### Rev02 (v3.0)

Focus:

- Major UI and visualization upgrade.

Key additions:

- Explorer-style split layout (`PanedWindow`).
- 4 core plots: level, error, flow, disturbance.
- Richer tank animation and status bar.

### Rev02a (v3.2)

Focus:

- Main branch for analysis and exports.

Key additions:

- Full disturbance modes (`step`, `sine`, `pulse`).
- Extended disturbance parameters.
- `EXPORT CSV` and `EXPORT PNG`.
- Real-time metrics (`Rise Time`, `Overshoot`, `Settling Time`).
- Setpoint change tracking for metric baseline.

### Rev03 (branch v3.1)

Focus:

- Branch experiment for early export and disturbance enhancements.

Key additions:

- `Step` and `Sine` disturbance mode.
- `EXPORT CSV`.

### Rev04 (branch v3.2)

Focus:

- Continued branch improvements from Rev03.

Key additions:

- `Pulse` disturbance mode with period/duty.
- `EXPORT PNG`.
- Automatic PID metrics.

### Rev05 (v3.3)

Focus:

- Active baseline for tuning and reporting workflow.

Key additions:

- PID presets (`Conservative`, `Balanced`, `Aggressive`).
- Settling band (`SP +/- 2%`) in level chart.
- `EXPORT JSON` including:
  - export timestamp and simulator version
  - model + tuning parameters
  - disturbance configuration
  - control performance metrics
  - full time-series history

## Installation and Run

## Prerequisites

- Python 3.10+ (recommended 3.12)
- Dependencies from `requirements.txt`

## Environment Setup (PowerShell)

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Run Simulator

```powershell
python .\tank_pid_single_window_Rev05.py
```

## Step-by-Step Run Guide (Windows + PowerShell)

1. Open this project folder in VS Code.
1. Open a PowerShell terminal in the project directory.
1. Verify Python is available:

```powershell
python --version
```

1. Create a virtual environment (one-time, if not already created):

```powershell
python -m venv .venv
```

1. Activate the virtual environment:

```powershell
.\.venv\Scripts\Activate.ps1
```

1. Install dependencies:

```powershell
pip install -r requirements.txt
```

1. Run the main app (`Rev05`):

```powershell
python .\tank_pid_single_window_Rev05.py
```

1. In the GUI, click `START` to begin simulation.
1. (Optional) Use `EXPORT CSV`, `EXPORT PNG`, or `EXPORT JSON`.
1. To stop, close the GUI window or press `Ctrl + C` in terminal.

If you already use another venv (for example `.venv3128`):

- Activate that environment instead of creating a new `.venv`.
- Example:

```powershell
& ".\.venv3128\Scripts\Activate.ps1"
```

## Quick Troubleshooting

1. Error: `running scripts is disabled on this system`

- Cause: PowerShell execution policy blocks `.ps1` scripts.
- Fix (current user scope):

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

1. Error: `No module named numpy` or `No module named matplotlib`

- Cause: dependencies are not installed in the active environment.
- Fix:

```powershell
pip install -r requirements.txt
```

1. App does not run due to Python path mismatch

- Fix: call Python directly from the intended environment:

```powershell
& ".\.venv3128\Scripts\python.exe" .\tank_pid_single_window_Rev05.py
```

1. GUI window does not appear or closes immediately

- Ensure you run from a local interactive terminal (not headless mode).
- Re-run from standard PowerShell and inspect any terminal error message.
- If needed, upgrade plotting package:

```powershell
pip install --upgrade matplotlib
```

1. Export button fails to save file

- Ensure the target folder is writable.
- Avoid invalid special characters in the filename.
- Try saving to a simple folder such as `Documents`.

## Export Notes

- `EXPORT CSV`: saves simulation history table.
- `EXPORT PNG`: saves current visualization snapshot.
- `EXPORT JSON`: saves complete simulation report.
- Export files are ignored in Git via `.gitignore` (`*.csv`, `*.png`, `*.json`).

## GitHub Sync Preparation

This repository already includes:

- `.gitignore` for venv, cache, editor files, and export outputs.
- `requirements.txt` for dependency reproducibility.
- `README.md` (Indonesian) and `README.en.md` (English).

If Git is not initialized yet:

```powershell
git init
git add .
git commit -m "Initialize tank PID simulator with documentation"
```

Connect to GitHub remote:

```powershell
git branch -M main
git remote add origin https://github.com/<username>/<repo>.git
git push -u origin main
```

## Recommended Workflow

- Use `Rev05` as the active development target.
- For every new feature:
  - update revision notes in source header
  - update both `README.md` and `README.en.md`
- Keep commits small and feature-focused for clean history.
