# Driving Behaviour Analysis from Phone Sensors

COS Senior Project. A C++ program that analyses smartphone accelerometer and GPS
recordings (made with the phyphox app) to:

1. **Detect aggressive acceleration and braking.** A threshold is taken from the
   Kaggle driving-behaviour dataset (largest acceleration among NORMAL rows,
   6.3141 m/s²). Readings above it are grouped by time into maneuvers, and on
   recordings with GPS each maneuver is labelled BRAKING, ACCELERATION or OTHER.
2. **Point out possible tailgating patterns.** Repeated braking followed quickly
   by acceleration, at sustained high speed, is counted in 30-second windows and
   compared with traffic recordings used as a reference.

A Python script plots the recordings together with everything the C++ program detected.

## Repository layout

```
Senior_Project.slnx                 Visual Studio solution
Senior_Project/
  DrivingAnalysis.h / .cpp          all classes and algorithms
  RawProcessing.cpp                 main(): runs the full analysis
  Visualization.py                  plots the C++ results
  test_motion_data.csv              Kaggle dataset (threshold source)
  raw_data2.csv                     phyphox recording without GPS
  recordings/<name>/                phyphox recordings
      Linear Accelerometer.csv      time, x, y, z
      Location.csv                  GPS (speed in column 4)
  results/                          created by the program (CSV results)
  graphs/                           created by Visualization.py (PNG figures)
Senior_Project_Tests/
  Tests.cpp                         unit tests
train_motion_data.csv               Kaggle training data (not used yet)
```

Recordings used:

| Folder | Purpose |
|---|---|
| `traffic`, `traffic_extra` | normal traffic, used as the negative reference |
| `highway` | simulated tailgating, used as the positive reference |
| `mixed` | unannotated trip |
| `traffic_accel_only` | traffic, acceleration only (no GPS) |

## Main classes

| Class | Role |
|---|---|
| `CsvReader` | Base class: opens a CSV, skips the header, splits rows, counts invalid rows |
| `AccelerationReader`, `GpsReader`, `MagnitudeReader` | Inherit from `CsvReader`; each parses one phyphox file format |
| `TailgatingAnalyzer` | Owns an `AccelerationReader` and a `GpsReader` and runs the tailgating pipeline on every recording |

Pipeline for tailgating: GPS-based forward-axis calibration (Pearson correlation)
→ 0.25 s moving average → braking/acceleration events → rapid brake→accel
switches (≤ 2 s) → 30 s windows with a GPS speed check (mean ≥ 60 km/h, ≥ 60 % of
readings ≥ 50 km/h) → warning if the switch count exceeds every traffic window.

## Requirements

- Windows with Visual Studio 2026 (C++ desktop workload, toolset v145, C++20).
  The code also builds with g++/clang (C++17 or newer).
- Only the C++ standard library is used.
- Optional, for plots: Python 3 with `pandas`, `numpy` and `matplotlib`
  (`pip install pandas numpy matplotlib`).

## Build and run

**Visual Studio:** open `Senior_Project.slnx`, select `x64`, build the solution.
Run `Senior_Project` with the working directory set to the `Senior_Project`
folder (the data paths are relative to it).

**Command line (alternative):**
```
cd Senior_Project
g++ -std=c++17 -O2 RawProcessing.cpp DrivingAnalysis.cpp -o analysis
./analysis
```

The program prints the threshold, the aggressive maneuvers for each recording,
and the tailgating analysis, and writes its results to `Senior_Project/results/`.

## Tests

Run the `Senior_Project_Tests` project in Visual Studio, or:
```
cd Senior_Project
g++ -std=c++17 -I. ../Senior_Project_Tests/Tests.cpp DrivingAnalysis.cpp -o tests
./tests
```
Expected last line: `All 34 unit tests passed.` The tests use synthetic data
(CSV readers, event detection, axis calibration, rapid switches, 30 s windows,
maneuver grouping, braking/acceleration labels) and do not need the recordings.

## Plots

Run the C++ program first, then from the `Senior_Project` folder:
```
python Visualization.py --all (or just run Visualization.py in an IDE)
```
For each recording this saves to `graphs/`:
- `<name>_overview.png`: acceleration, magnitude with the Kaggle threshold and the
  detected maneuvers, and GPS speed with the 30 s windows (warning windows in red,
  switch counts on top, each rapid switch marked).
- `<name>_maneuver_NN.png`: close-ups of the strongest maneuvers.
- `<name>_tailgating_NN.png`: close-ups of every `POSSIBLE_TAILGATING_PATTERN` window.

A single file: `python Visualization.py --file recordings/highway/"Linear Accelerometer.csv"`.

## Results (current recordings)

- Kaggle threshold: 6.3141 m/s².
- `raw_data2.csv`: 91 of 248,770 readings above the threshold, grouped into 34 maneuvers
  (17 of them a single reading).
- GPS recordings: no convincing aggressive maneuver; most exceedances are within
  8 s of the recording start/end (phone handling).
- Tailgating: traffic maximum 3 switches / 30 s, so the warning threshold is 4.
  The simulated-tailgating recording gets 4 warning windows (90–120, 150–180,
  210–240, 240–270 s); both traffic recordings and the mixed trip get none.

## Limitations

- A warning means "rapid switching at speed", not measured following distance.
- The traffic recordings were used to set the threshold, so their zero warnings
  are not independent validation. The mixed trip has no annotations.
- The Kaggle threshold is the maximum of the NORMAL rows of the test file.
- Raw magnitude spikes can come from moving the phone; maneuvers near the
  recording edges are marked, but one mid-recording "acceleration" in `traffic`
  happens while the car is stationary.
- `raw_data2.csv` has no GPS, so its maneuvers cannot be labelled braking/acceleration.
- Fixed 30 s windows can split a pattern at a window boundary.
