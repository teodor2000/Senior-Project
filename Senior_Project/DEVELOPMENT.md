# Development Log

## Baseline

Current implementation:
- CSV input processing
- Kaggle normal-driving reference threshold
- phyphox acceleration comparison
- Separate Python visualization

Current limitations:
- No distinction between acceleration and braking
- No repeated-event detection
- No traffic-context detection

Next task:
Implement signed acceleration and braking event detection.


## Signed Acceleration Analysis

### Changes made
- Added the inspectAccelerationAxes() function to RawProcessing.cpp.
- Added a file-opening check for the phyphox CSV.
- Added validation for acceleration values.
- Added minimum and maximum values for the X, Y and Z axes.
- Changed the output from "Aggressive events detected" to "Readings above threshold".

### Testing
- Built the project using Visual Studio in Debug x64.
- Ran the program using raw_data2.csv.
- Confirmed that the original threshold calculation still works.

### Results
- Normal threshold: 6.3141 m/s^2
- Total records: 248770
- Readings above threshold: 91

Axis inspection:
Valid readings: 248770
Skipped readings: 0
X axis: min = -10.8787, max = 15.5735
Y axis: min = -15.0181, max = 7.53121
Z axis: min = -9.77832, max = 25.7076

### Next steps
- Determine which acceleration axis represents forward vehicle movement.
- Identify acceleration and braking events separately.
- Test the detection algorithm using known acceleration values.


## Acceleration and Braking Event Detection

### Implementation
Added MotionSample and MotionEvent structures.

Added classifyMotion() to classify signed acceleration
as accelerating, braking or neutral.

Added detectMotionEvents() to group consecutive
measurements into individual events.

Added countAccelBrakePairs() to recognize acceleration
followed by braking within a specified time window.

### Testing
Five synthetic test cases were created.

Tested:
1. Near-zero acceleration
2. Short acceleration spikes
3. Individual event detection
4. Acceleration-braking pair detection
5. Braking without preceding acceleration

Result:
PASS: No movement = no events
PASS: Short acceleration spike ignored
PASS: Four events detected
PASS: Two acceleration-braking pairs
PASS: Braking alone is not a pair
5/5 tests passed

### Current limitations
The algorithm has only been tested with synthetic data.
The real phone acceleration axis is not yet calibrated.
The algorithm does not yet account for stop-and-go traffic.

### Next steps
Calibrate the sensor orientation.
Connect real phyphox acceleration data.
Add timestamp validation.
Detect repeated acceleration-braking cycles.
Use GPS speed to identify stop-and-go traffic.

## November 26, 2026 — Acceleration and Braking Sequence Detection

### 1. Existing functionality verified

Built and ran the original C++ program successfully in Visual Studio using Debug x64.

Results:
- Normal acceleration threshold calculated from Kaggle data: 6.3141 m/s²
- Total phyphox records processed: 248,770
- Readings above the threshold: 91
- Program exited successfully with code 0

The existing threshold analysis remained functional after adding new features.

### 2. Signed acceleration analysis

Added `inspectAccelerationAxes()` to examine the X, Y, and Z acceleration components separately.

The function:
- Reads acceleration values from a CSV file.
- Checks whether the file can be opened.
- Validates numerical measurements.
- Calculates minimum and maximum values for each axis.
- Counts valid and skipped readings.

Testing with `raw_data2.csv`:
- Valid readings: 248,770
- Skipped readings: 0

### 3. Basic motion event detection

Implemented:
- `MotionSample` and `MotionEvent` data structures.
- `classifyMotion()` to distinguish acceleration, braking, and neutral readings.
- `detectMotionEvents()` to group sustained measurements into events.
- `countAccelBrakePairs()` to identify acceleration followed by braking.

Added five synthetic tests.

**Test results: 5/5 passed.**

The tests cover near-zero acceleration, short spikes, individual event detection, acceleration–braking pairs, and braking without preceding acceleration.

### 4. New phyphox recording format

Created a combined phyphox experiment using:
- Linear acceleration
- Location (GPS)
- Requested acceleration sampling rate: 50 Hz

A short hand-held recording was exported to verify the data format.

The new acceleration CSV contains timestamps and X, Y, and Z acceleration values.

### 5. Acceleration–braking sequence analysis

Added `analyzeAccelBrakeSequences()` to process the new phyphox acceleration CSV.

The algorithm is designed to:
- Read timestamped acceleration samples.
- Smooth the acceleration signal.
- Identify sustained acceleration and braking events.
- Count acceleration followed by braking.
- Identify repeated alternating acceleration–braking sequences.

Initial test with the hand-held recording:
- Usable samples: 736
- Skipped samples: 0
- Acceleration events: 0
- Braking events: 0
- Acceleration–braking pairs: 0
- Repeated alternating sequences: 0

The program built and ran successfully.

This recording was not collected while driving, so it does not validate the accuracy of driving-event detection.

### 6. Current limitations

- The new sequence detector has not yet been verified using the synthetic driving CSV.
- The phone's longitudinal acceleration axis and sign still need calibration.
- The current sequence detector does not use GPS speed.
- The thresholds and filtering parameters are provisional.
- Repeated acceleration and braking cannot independently establish tailgating.
- The original threshold counter still uses the misleading output label "Aggressive events detected", which should be changed to "Readings above threshold".

### 7. Next development steps

1. Test the sequence detector with known synthetic acceleration and braking patterns.
2. Record actual driving data using a securely mounted phone.
3. Calibrate the forward acceleration axis.
4. Implement CSV loading and synchronization for acceleration and GPS data.
5. Distinguish stop-and-go traffic from higher-speed acceleration–braking patterns.
6. Improve automated testing and generate driving-behaviour reports.



## November 29, 2026 — XYZ Loading and GPS-Assisted Axis Calibration

### Changes implemented
- Added `AccelXYZ` and `loadAccelerationXYZ()` to read timestamped X, Y and Z measurements from phyphox CSV files with numerical and timestamp validation.
- Added `calibrateLongitudinalAxis()` to compare GPS-derived speed changes with mean X/Y/Z acceleration over corresponding time intervals.
- Added `printAxisCalibration()` for a transparent comparison of correlation values and selected axis/sign.
- Added two synthetic checks: an intentionally reversed X-axis, and insufficient GPS data.

### Verification
- C++17 compilation: passed (g++ build outside Visual Studio).
- Visual Studio Debug x64 execution: not run separately for this batch; see the final Visual Studio verification (December 2, 2026) at the end of this log.
- Synthetic calibration tests: 2/2 passed (g++ build outside Visual Studio).
- Observed candidate axes: traffic +Z (r=0.388); simulated tailgating -X (r=-0.534); mixed +Z (r=0.525). Preliminary calibration only.

### Limitations and next steps
- Correlations are an initial axis-direction estimate, not a fully validated orientation solution.
- GPS-derived acceleration is noisy, and phone placement may differ between recordings.
- The existing `analyzeAccelBrakeSequences()` still uses the Y-axis; this change does not yet modify its event counts or issue possible-tailgating warnings.
- Next: use the calibrated signal in event detection, then compare rapid switches with the traffic reference.


## Cleanup of superseded GPS-only detector (November 29, 2026)

### Reason for change
The project scope now focuses on (1) Kaggle-based acceleration magnitude threshold exceedances and (2) rapid acceleration–braking switching as a possible tailgating warning, interpreted alongside GPS speed and a traffic reference. The previous speed-only oscillation detector was an exploratory prototype and is not the final warning method.

### Source changes
- Removed `SpeedDipEvent`, `smoothGpsSpeed()`, `detectHighSpeedDips()`, `countHighSpeedOscillationClusters()`, `analyzeHighSpeedOscillations()`, and `runHighSpeedOscillationTests()`.
- Removed two redundant blocks of speed-only analysis and associated test calls from `main()`.
- Retained `loadGpsSpeed()` and `analyzeGpsContext()` for speed processing and context; retained the signed acceleration functions and original motion-event tests.
- Corrected the console output from `Aggressive events detected` to `Readings above threshold` because the Kaggle baseline counts measurements, not independently verified aggressive-driving events.
- If the GPS calibration batch has already been added, its XYZ loader, axis calibration, and calibration tests remain unchanged.

### Verification
- C++17 compilation check: PASS.
- Visual Studio Debug x64 build: not run separately for this batch; see the final Visual Studio verification (December 2, 2026) at the end of this log.
- Original event detector tests: 5/5 passed (g++ build).
- Axis calibration tests: 2/2 passed (g++ build).
- Input-file and GPS analysis run: see the final Visual Studio verification (December 2, 2026) at the end of this log.

### Next implementation
Integrate calibrated signed acceleration with the rapid-switching detector, then compare those intervals with the traffic reference before generating a `POSSIBLE_TAILGATING_PATTERN` warning. Do not label the warning as confirmed tailgating.


## November 29, 2026 — Calibrated Motion Events and Additional Traffic Data

### New recordings inspected
- Additional traffic recording (combined phyphox sensors): `940 27.11` is approximately 13 minutes 13 seconds, with 39,739 acceleration samples and 795 GPS records (793 with valid speed).
- Acceleration-only recording: `Acceleration (without g)` is approximately 23 minutes 41 seconds, with 142,490 valid samples and no corresponding GPS data. It is not synchronized with the 940 recording.
- The new combined recording has an average GPS speed of approximately 14.02 km/h and a maximum of approximately 58.15 km/h. It is additional low-speed reference data, not confirmed proof of safe behaviour.
- In the acceleration-only recording, 45 of 142,490 readings exceed the existing 6.3141 m/s^2 Kaggle reference; these are readings, not independent driving events.

### Changes to RawProcessing.cpp
- Replaced the redundant Y-axis-only `analyzeAccelBrakeSequences()` implementation with a real-recording analysis that reuses existing `loadAccelerationXYZ()`, `loadGpsSpeed()`, `calibrateLongitudinalAxis()` and `detectMotionEvents()`.
- Added `smoothLongitudinalAcceleration()` to project the selected signed sensor axis and apply a trailing 0.25-second mean. Smoothing resets across timestamp gaps.
- Added `detectContinuousEvents()` to process separate timestamp-continuous segments using the existing motion-event detector.
- Added `countRapidBrakeAccelSwitches()` to identify braking-like deceleration followed by acceleration in two seconds or less. Also report acceleration-to-braking pairs as a diagnostic.
- Added `analyzeCalibratedAccelBraking()` to analyse the three earlier GPS-equipped recordings plus the new 940 traffic recording.
- Added four synthetic tests in `runCalibratedSwitchTests()` (reversed X axis, event order, isolated acceleration, and non-rapid changes).
- Added a file-open/empty NORMAL-class check for the Kaggle threshold and a file-open check for the original acceleration comparison, preventing misleading output if data files are missing.
- Permitted a slightly negative initial time value from the phyphox acceleration export (such as -0.001 s) while still rejecting unordered timestamps.

### Preliminary results with provisional parameters
Parameters: signed acceleration threshold +/-0.30 m/s^2; minimum event duration 0.30 s; smoothing 0.25 s; maximum brake-to-acceleration interval 2 s.

| Recording | Selected axis (GPS-calibrated) | Rapid brake-to-acceleration switches |
|---|---|---:|
| Simulating Traffic | +Z (r approximately 0.388) | 0 |
| Simulating Tailgating | -X (r approximately -0.534) | 27 |
| Normal mixed with Sim tail | +Z (r approximately 0.525) | 2 |
| New traffic recording (940 27.11) | +Y (r approximately 0.797) | 22 |

The new traffic recording is approximately three times longer than the simulated-tailgating recording, so direct event counts must not be compared without normalizing by duration. Approximate rates are 1.66 vs 5.83 switches/minute, respectively. Differences are preliminary, and the dataset is too limited to assert sensitivity or specificity.

### Verification
- C++17 compilation with warnings enabled: PASS (g++ build outside Visual Studio).
- Existing synthetic motion tests: 5/5 PASS (g++ build outside Visual Studio).
- Existing axis calibration tests: 2/2 PASS (g++ build outside Visual Studio).
- New calibrated-switch tests: 4/4 PASS (g++ build outside Visual Studio).
- Four real GPS-equipped acceleration CSV files loaded and analysed.
- Original full Kaggle and raw_data2.csv files were not available in the g++ test environment at the time; a small test fixture was used to exercise the baseline path. The full 6.3141 m/s^2 / 248,770 readings result was confirmed later; see the final Visual Studio verification (December 2, 2026) at the end of this log.
- Visual Studio Debug x64 build and run: see the final Visual Studio verification (December 2, 2026) at the end of this log.

### Limitations and next batch
- Classification still uses one GPS-calibrated signed axis per recording. Axis changes and weak correlations need careful interpretation.
- Neither acceleration nor GPS proves actual following distance or confirms use of the brake pedal.
- No tailgating warning is generated yet: this batch only measures switching events.
- Next: calculate rapid switching within 30-second windows, synchronize those windows to the GPS speed profile, compare against both traffic recordings, and add synthetic warning/negative-reference tests.
- Do not choose thresholds solely to maximize warnings on the recording labeled simulated tailgating. Validate with held-out segments or new recordings and document ambiguous results.

## November 29, 2026 — Separate Unit Tests from Application

### Reason
The existing single `RawProcessing.cpp` file mixed production algorithms, real-recording analysis, and synthetic unit tests. The program also executed all tests during every normal data-analysis run. This change organizes the same functionality into separate source files and provides a standalone unit-test executable. It does not change the detection thresholds, event algorithms, calibration calculations, or recording data.

### File organization
- `RawProcessing.cpp`: production `main()` only; evaluates the Kaggle reference and runs the real-recording analyses. Does **not** invoke tests.
- `DrivingAnalysis.h`: shared data structures and declarations for functions used by the application and unit tests.
- `DrivingAnalysis.cpp`: existing production algorithms (CSV loading, reference threshold, GPS context, axis calibration, smoothing, event detection, rapid-switch counting, and report output).
- `Tests.cpp`: moved `runDetectorTests()`, `runAxisCalibrationTests()`, and `runCalibratedSwitchTests()` into a separate executable with its own `main()`.
- No C++ classes, external testing frameworks, or changes to detection results were introduced.

### Build and testing
Both executables must link `DrivingAnalysis.cpp`. `RawProcessing.cpp` and `Tests.cpp` must **not** be built into the same executable because both contain `main()`.

Example C++17 builds from this folder:

```bash
g++ -std=c++17 RawProcessing.cpp DrivingAnalysis.cpp -o DrivingApp
g++ -std=c++17 Tests.cpp DrivingAnalysis.cpp -o DrivingTests
```

- g++ build outside Visual Studio: both targets compile under C++17 with `-Wall -Wextra -pedantic`.
- `DrivingTests`: 11/11 synthetic checks passed (5 event, 2 calibration, 4 rapid-switch checks).
- `DrivingApp`: real-recording analysis continues to run without printing unit-test results (checked with available recorded data and a small Kaggle-baseline fixture).
- Visual Studio Debug x64 build of the newly separated projects: see the final Visual Studio verification (December 2, 2026) at the end of this log.

### Current limitations and next step
- Unit tests are synthetic and should not be represented as accuracy metrics for real driving.
- The calibration remains preliminary; the prototype does not yet output possible-tailgating warnings.
- Next development batch: group rapid switches into 30-second intervals and combine them with GPS speed and both traffic references.

## November 30, 2026 — Combined 30-Second Switching and GPS Warning Prototype

### Implementation
- Added `SwitchWindow` and `buildSwitchWindows()` to count rapid **braking-like deceleration → acceleration** transitions in fixed, non-overlapping 30-second windows. A transition must begin within two seconds after the previous braking event ends; it is assigned to the window containing the acceleration event's start time.
- Computed each window's mean GPS speed and fraction of GPS readings at or above 50 km/h. The provisional higher-speed gate requires mean speed >= 60 km/h, >= 60% of readings at >= 50 km/h, at least 10 GPS readings, at least 15 seconds of observation, and no GPS gap longer than three seconds.
- Added `deriveTrafficSwitchReference()`. It uses the **maximum 30-second switch count across both traffic recordings**, without considering their GPS speeds. The provisional switch threshold is `max(3, trafficMaximum + 1)`.
- Before enabling warnings, the simulated-tailgating reference must contain at least two high-speed windows meeting the reference-derived switch count. Otherwise the traffic comparison is **inconclusive** and warnings are suppressed.
- Added `isPossibleTailgatingWindow()` and `analyzeDrivingScenarios()` for the four GPS-equipped recordings, all analysed through the same pipeline.
- Removed the older `analyzeCalibratedAccelBraking()` and unused GPS context/axis-printing wrappers. Kept baseline Kaggle processing, XYZ loading, calibration, smoothing, event detection, and existing tests. The production `main()` calls one combined analysis, rather than repeatedly loading and analysing the same scenarios through independent diagnostic functions.
- Added nine synthetic unit tests to the separate tests executable, covering window allocation, sustained speed, low-speed exclusion, incomplete GPS, both traffic references, provisional positive-reference support, inconclusive comparisons, and missing input.

### Independent build and test results
- Production and test executables compiled using `g++ -std=c++17 -O2 -Wall -Wextra -pedantic`.
- All 20/20 synthetic unit tests passed: 5 basic motion, 2 axis calibration, 4 rapid switching, and 9 window/reference/warning tests.
- Real-recording analysis results (provisional parameters):

| Recording | Rapid brake→accelerate switches | Highest count / 30 s | Warning windows |
|---|---:|---:|---:|
| Original simulated traffic | 0 | 0 | 0 |
| Additional traffic (940 27.11) | 22 | 3 | 0 |
| Simulated tailgating | 27 | 5 | 4 |
| Mixed, unannotated recording | 2 | 2 | 0 |

- Traffic reference maximum was 3 switches / 30 s; provisional threshold was therefore 4. Four high-speed windows in the simulated-tailgating recording met the warning criteria: **90–120 s**, **150–180 s**, **210–240 s**, and **240–270 s**.
- The original `test_motion_data.csv` and `raw_data2.csv` were not available in the g++ test environment at the time. A two-row baseline fixture was used to check executable flow; the full 6.3141 m/s² baseline and 248,770 records were confirmed later; see the final Visual Studio verification (December 2, 2026) at the end of this log.
- Visual Studio Debug x64 verification of this batch: see the final Visual Studio verification (December 2, 2026) at the end of this log.

### Interpretation and limitations
- A `POSSIBLE_TAILGATING_PATTERN` label indicates rapid deceleration–acceleration switches **while moving at sustained higher speed**, not proof of close following. No distance to the preceding vehicle or actual brake-pedal signal is available.
- Both traffic recordings were used to derive the threshold; therefore **zero alerts in those recordings are not independent validation evidence**. The simulated reference was used to check whether the negative-derived threshold separated the pilot recordings. The positive simulation and traffic recordings do not constitute independent ground-truth labels.
- The mixed recording contains no annotated time where the simulated behaviour begins. Its lack of warnings may indicate missed behaviour or a truly less pronounced pattern; it cannot be scored as a correct negative. Obtain time annotations or independent new recordings for meaningful sensitivity/false-positive evaluation.
- A different longitudinal sensor axis is calibrated per recording using GPS from the recording itself. This is acceptable for exploratory batch processing but does not validate transfer to unseen trips or guarantee sensor orientation is fixed. A separate calibration phase or consistent phone mount would improve methodology.
- Thirty-second fixed windows can split a pattern at window boundaries; partial final windows are not evaluated. Speed thresholds and acceleration-event thresholds remain provisional and should not be portrayed as established safety standards.
- Avoid unsafe manoeuvres to collect more positive examples. No changes to original recordings were made.

### Remaining steps
1. Build both Visual Studio projects, run real CSV files, and confirm 20/20 unit tests.
2. Obtain or annotate the actual timing of the simulated behaviour in the mixed recording. Evaluate missed and false warnings and document limitations.
3. Validate with separately collected, safely obtained trips before claiming detection performance; then finish README, final report, and presentation.

### November 30, 2026 — Acceleration Visualization Improvements
### Implementation
- Added a standalone Visualization.py replacement for exploratory Matplotlib charts; production C++ algorithms are unchanged.
- Supports both raw_data2.csv/`Raw Data.csv` columns (Linear Acceleration x/y/z) and the new phyphox Linear Accelerometer.csv columns (X/Y/Z), as well as optional matching GPS velocity.
- Added full-trip acceleration and magnitude overviews, retaining per-block minimum and maximum samples so plotting downsampling does not hide sharp spikes.
- Added a second, focused overview with explicitly marked vertical clipping and automatically selected 16-second close-ups that use local axis limits so peaks are legible.
- Added optional GPS speed plots, a separate Kaggle X-axis reference plot, and export of peak times/values to CSV. The optional numerical magnitude guide is not a driving-behaviour decision threshold.
- Excluded the first and last eight seconds from the automatic close-up selection by default to reduce possible phone-handling artifacts; these samples remain in the full overview.
### Verification
- python -m py_compile Visualization.py: passed.
- Tested on the simulated-tailgating CSV with matching GPS, the 13-minute additional traffic recording with GPS, and the long acceleration-only CSV; PNG figures and peak-summary CSV files were generated successfully.
- Windows Python (PyCharm) verification: see the final Visual Studio verification (December 2, 2026) at the end of this log.
### Limitations
- Peak selection is based on 3D acceleration magnitude and is for visualization only. It is separate from the C++ brake/acceleration switching and POSSIBLE_TAILGATING_PATTERN classification.
- A spike near the recording start/end could reflect phone handling, not driving behaviour. The focused overview intentionally clips the tallest peaks; use the full overview and detail images for their actual amplitudes.
- Future thesis figures should include source recording, time interval, units, and a note distinguishing magnitude outliers from possible-tailgating warnings.

## December 2, 2026 — Final Verification in Visual Studio

Final check of the merged `main` branch on my own computer, after the maneuver grouping, CsvReader classes, braking/acceleration labels and plotting changes.

### Environment
- Computer: 13th Gen Intel Core i9-13900H, 16 GB RAM, Windows 11 Home
- Visual Studio 2026 (toolset v145), Debug x64 and Release x64; PyCharm with pandas, NumPy and Matplotlib.

### Results
- Both projects (`Senior_Project` and `Senior_Project_Tests`) build without errors.
- Unit tests: all 34 passed (3 reader, 5 motion event, 2 calibration, 4 rapid switch, 9 window/warning, 7 grouping, 4 direction).
- Kaggle reference threshold: 6.3141 m/s^2.
- `raw_data2.csv`: 248,770 rows, 0 skipped, 91 readings above the threshold, grouped into 34 maneuvers (17 single readings).
- Acceleration-only traffic recording: 142,490 rows, 45 readings above the threshold, 2 maneuvers.
- Traffic maximum 3 switches per 30 s, so the required count is 4. Warnings only in the simulated-tailgating drive: 90–120 s, 150–180 s, 210–240 s and 240–270 s. No warnings in the two traffic drives or the mixed drive.
- 14 CSV files written to `results/`; the plotting script produced 16 images in `graphs/` that match the console output.
- Full analysis run time (whole program, measured with PowerShell `Measure-Command`, console output suppressed): about 1.0 s for the Release x64 build and about 19.5 s for the Debug x64 build. The Debug build is much slower because of Visual Studio's debug checks on every container access.

### Notes
- Earlier entries marked "g++ build outside Visual Studio" were compiled and tested outside Visual Studio when they were written; this run confirms the final version in Visual Studio.

