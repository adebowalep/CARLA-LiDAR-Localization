# CARLA 0.9.9.4 run data

Copied from the course VM (8–9 December 2026). NDT, default settings, medium
speed. File times and names inside the logs use the VM's clock.

| Folder | VM run | What it shows |
|---|---|---|
| [passing-run](passing-run) | 20261209-001153 | **The graded drive.** 170.3 m, mean error 0.128 m, max 0.437 m, 2058 scans |
| [first-pass-then-lost](first-pass-then-lost) | 20261209-000729 | Passed at 170.2 m (max 0.55 m), left running, error first exceeded 1.2 m at about 187 m and reached 5.6 m |
| [diagnostics](diagnostics) | earlier | Run before the LiDAR axis fix, the 16-orientation test, a start before the simulator was ready, CARLA's console output |

Each run folder holds `log.csv` (one row per scan), `console.txt` (the result),
`viewer.png` (saved by the application when it closed) and `plots/`.
