# Railway Track and Switch Recognition from 3D LiDAR

This Python project turns mobile laser scans into 3D rail lines and follows both routes where a track splits at a switch. The resulting geometry can support rail asset mapping, inspection planning, and comparisons between surveys.

[Interactive demo](#interactive-demo) · [Dataset](#dataset) · [Results](#results) · [Getting started](#getting-started)

## Interactive demo

![The Open3D viewer selects a starting position, fits two rail windows, and traces the main route in gold and the switch branch in purple.](media/railway-tracking-demo.gif)

The demo uses a starting position from the original Vancouver example. Choose a start, confirm the green and red rail windows, and press **Play**. The viewer follows the main route in gold, then returns to the switch to trace the alternate route in purple.

## How it works

A Kalman filter predicts where to look for the next pair of rails. Height clustering and robust line fitting update the rail positions from the surrounding LiDAR points. The tracker uses model selection and switch templates to detect branches and trace each route. The Python implementation follows the supplied C++ algorithm. [Research paper](Multi-Railway_Track_and_Switch_Region_Recognition_Using_Mobile_Laser_Scanning_Data.pdf)

## Dataset

Thales Canada supplied the Vancouver mobile laser scanning (MLS) dataset, collected in 2016 with a Teledyne Optech Lynx SG1 scanner mounted on an inspection train. The nine evaluation paths cover two main tracks, five yard tracks, and two shorter tracks. The raw LAS tiles and annotated reference data are kept locally.

![Top-down view of a sampled Vancouver rail yard point cloud colored by elevation, with a 20 m scale bar.](media/vancouver-point-cloud.png)

## Results

Across the nine Vancouver paths, the Python extraction produced **4.48 km** of rail geometry with **2.04 cm** mean horizontal error and matched **99.47%** of annotated rail points to the extracted geometry.

We scored the Python predictions and the original team's saved rail lines on the same 24 annotated reference parts. Source precision and recall use the supplied 2018 evaluator's counting rules. Paths 3–9 used reference-assisted seeds and reviewed traces. [Evaluation guide](docs/PYTHON_EVALUATION.md)

<details>
<summary><strong>Table 1-style benchmark for all nine Vancouver paths</strong></summary>

| Path | Model | Length XY (m) | Horizontal mean ± SD (cm) | Absolute vertical mean ± source SD (cm) | Source precision (%) | Source recall (%) | Positives assigned (%) |
|---|---|---:|---:|---:|---:|---:|---:|
| 1 | Python | 1,580.21 | 1.87 ± 1.26 | 2.30 ± 4.96 | 87.10 | 98.90 | 99.89 |
| 1 | Team’s saved vectors | 1,580.62 | 1.90 ± 1.33 | 3.13 ± 6.71 | 79.36 | 98.78 | 99.94 |
| 2 | Python | 1,577.89 | 1.90 ± 1.36 | 2.45 ± 5.25 | 85.11 | 98.36 | 99.81 |
| 2 | Team’s saved vectors | 1,578.54 | 1.93 ± 2.87 | 3.21 ± 6.89 | 77.16 | 97.98 | 99.92 |
| 3 | Python | 336.01 | 2.29 ± 1.75 | 2.25 ± 4.97 | 87.58 | 88.64 | 99.50 |
| 3 | Team’s saved vectors | 337.84 | 2.81 ± 2.36 | 2.99 ± 6.39 | 83.57 | 85.51 | 99.88 |
| 4 | Python | 179.15 | 2.29 ± 1.72 | 2.07 ± 4.45 | 87.08 | 94.14 | 98.06 |
| 4 | Team’s saved vectors | 180.21 | 2.85 ± 2.46 | 3.53 ± 7.49 | 77.40 | 90.85 | 99.16 |
| 5 | Python | 212.30 | 2.39 ± 1.99 | 2.25 ± 4.91 | 84.39 | 93.71 | 99.54 |
| 5 | Team’s saved vectors | 212.67 | 2.60 ± 2.26 | 3.66 ± 7.76 | 75.59 | 91.46 | 99.77 |
| 6 | Python | 239.25 | 2.13 ± 1.74 | 2.90 ± 6.26 | 78.36 | 45.88 | 98.80 |
| 6 | Team’s saved vectors | 240.01 | 2.50 ± 2.03 | 3.82 ± 8.10 | 71.54 | 43.86 | 99.16 |
| 7 | Python | 263.32 | 1.96 ± 1.60 | 3.45 ± 7.29 | 69.17 | 48.45 | 99.41 |
| 7 | Team’s saved vectors | 264.38 | 2.00 ± 1.56 | 4.75 ± 9.93 | 56.38 | 48.17 | 99.59 |
| 8 | Python | 46.09 | 2.54 ± 2.05 | 2.04 ± 4.59 | 88.08 | 89.83 | 97.56 |
| 8 | Team’s saved vectors | 46.95 | 3.02 ± 2.53 | 2.62 ± 5.71 | 85.43 | 87.74 | 98.87 |
| 9 | Python | 45.68 | 2.75 ± 2.58 | 2.03 ± 4.58 | 86.17 | 84.79 | 96.08 |
| 9 | Team’s saved vectors | 47.56 | 3.08 ± 2.80 | 2.71 ± 5.86 | 83.73 | 83.55 | 99.41 |
| Total | Python | 4,479.90 | 2.04 ± 1.56 | 2.42 ± 5.25 | 84.66 | 86.26 | 99.47 |
| Total | Team’s saved vectors | 4,488.78 | 2.20 ± 2.27 | 3.33 ± 7.11 | 77.06 | 85.33 | 99.78 |

</details>

## Getting started

Run the built-in example in Python 3.10 or newer. It generates a synthetic point cloud and runs the tracking pipeline without a dataset download.

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -e .
python -m railway_mls pipeline-demo --scenario straight
```

To open the interactive viewer, run these commands from a graphical desktop with OpenGL.

```bash
python -m pip install -e ".[viewer]"
python -m railway_mls view /path/to/scene.las
```

Click **Pick two points**, then Ctrl-click two points on the cloud to set the starting position and direction. Confirm the fitted windows and press **Play**. If `Vancouver/Thales_11_20Las/16.las` is available locally, run `python -m railway_mls view` and click **Use Vancouver source example**. [Viewer guide](docs/PYTHON_VIEWER.md)

For batch extraction and benchmark reporting, see `python -m railway_mls predict-rails --help` and `python -m railway_mls table1-report --help`. [Pipeline guide](docs/PYTHON_PIPELINE.md)

## Technology stack

**Python and NumPy** handle geometry, fitting, and tracking. **laspy and lazrs** read LAS and LAZ point clouds. **Open3D** powers the desktop viewer, and **Matplotlib** generates evaluation plots. The original **C++/CLI** code uses **PCL** and **VTK**.

## Repository structure

| Location | Contents |
| --- | --- |
| [`src/railway_mls/`](src/railway_mls/) | Python tracker, interactive viewer, and evaluation CLI |
| [`ADE code/`](ADE%20code/) | Original C++ implementation |
| [`configs/`](configs/) | Vancouver prediction and evaluation configurations |
| [`tests/`](tests/) | Geometry, tracking, and evaluation tests |
| [`docs/`](docs/) | Usage guides and algorithm reference |
