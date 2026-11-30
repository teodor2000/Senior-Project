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
- C++17 compilation: passed in an independent test environment (Visual Studio confirmation pending).
- Visual Studio Debug x64 execution: [PENDING].
- Synthetic calibration tests: 2/2 passed in an independent test environment (Visual Studio confirmation pending).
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
- Visual Studio Debug x64 build: [ADD RESULT].
- Original event detector tests: [ADD ACTUAL RESULT].
- Axis calibration tests, if implemented: [ADD ACTUAL RESULT].
- Input-file and GPS analysis run: [ADD ACTUAL RESULT].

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
- C++17 compilation with warnings enabled: PASS (independent environment).
- Existing synthetic motion tests: 5/5 PASS (independent environment).
- Existing axis calibration tests: 2/2 PASS (independent environment).
- New calibrated-switch tests: 4/4 PASS (independent environment).
- Four real GPS-equipped acceleration CSV files loaded and analysed.
- Original full Kaggle and raw_data2.csv files were not available in the independent environment; a small test fixture was used to exercise the baseline path. Verify the original 6.3141 m/s^2 / 248,770 readings result in Visual Studio.
- Visual Studio Debug x64 build and run: **[PENDING USER VERIFICATION]**.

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

- Independent environment: both targets compile under C++17 with `-Wall -Wextra -pedantic`.
- `DrivingTests`: 11/11 synthetic checks passed (5 event, 2 calibration, 4 rapid-switch checks).
- `DrivingApp`: real-recording analysis continues to run without printing unit-test results (checked with available recorded data and a small Kaggle-baseline fixture).
- Visual Studio Debug x64 build of the newly separated projects: **pending local verification**.

### Current limitations and next step
- Unit tests are synthetic and should not be represented as accuracy metrics for real driving.
- The calibration remains preliminary; the prototype does not yet output possible-tailgating warnings.
- Next development batch: group rapid switches into 30-second intervals and combine them with GPS speed and both traffic references.
