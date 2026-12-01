#include "DrivingAnalysis.h"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <utility>
#include <vector>

using namespace std;

// Synthetic unit tests: run separately from the production driving analysis.

bool runDetectorTests() {
    const double threshold = 1.5;
    const double minDuration = 0.3;

    int passed = 0;
    int total = 0;

    auto check = [&](bool condition, const char* label) {
        total++;

        if (condition)
            passed++;

        cout << (condition ? "PASS: " : "FAIL: ")
            << label << "\n";
        };

    // Test 1: Almost no acceleration.
    vector<MotionSample> stationary = {
        {0.0, 0.0},
        {0.5, 0.2},
        {1.0, -0.1}
    };

    check(
        detectMotionEvents(stationary, threshold, minDuration).empty(),
        "No movement = no events"
    );

    // Test 2: A very short acceleration spike.
    vector<MotionSample> spike = {
        {0.0, 0.0},
        {0.1, 2.0},
        {0.2, 0.0}
    };

    check(
        detectMotionEvents(spike, threshold, minDuration).empty(),
        "Short acceleration spike ignored"
    );

    // Tests 3 and 4: Two acceleration-braking cycles.
    vector<MotionSample> sequence = {
        {0.0, 0.0},
        {0.2, 2.0},
        {0.6, 2.0},
        {0.8, 0.0},

        {1.0, -2.0},
        {1.4, -2.0},
        {1.6, 0.0},

        {2.0, 2.3},
        {2.4, 2.3},
        {2.6, 0.0},

        {3.0, -2.3},
        {3.4, -2.3},
        {3.6, 0.0}
    };

    auto events = detectMotionEvents(
        sequence, threshold, minDuration
    );

    check(
        events.size() == 4,
        "Four events detected"
    );

    check(
        countAccelBrakePairs(events, 10.0) == 2,
        "Two acceleration-braking pairs"
    );

    // Test 5: Braking without prior acceleration.
    vector<MotionSample> braking = {
        {0.0, -2.0},
        {0.4, -2.0},
        {0.6, 0.0}
    };

    auto brakingEvents = detectMotionEvents(
        braking, threshold, minDuration
    );

    check(
        brakingEvents.size() == 1 &&
        countAccelBrakePairs(brakingEvents, 10.0) == 0,
        "Braking alone is not a pair"
    );

    cout << passed << "/" << total
        << " tests passed\n";

    return passed == total;
}

bool runAxisCalibrationTests() {
    vector<GpsSpeedReading> gps = { {0.0, 60.0} };
    vector<AccelXYZ> accel;
    double speedMs = 60.0 / 3.6;

    for (int second = 1; second <= 50; ++second) {
        double knownAcceleration = ((second % 7) - 3) * 0.22;
        speedMs += knownAcceleration;
        gps.push_back({ static_cast<double>(second), speedMs * 3.6 });
        for (int j = 1; j <= 10; ++j) {
            double t = second - 1 + j * 0.1;
            accel.push_back({ t,
                -knownAcceleration + 0.02 * sin(second), // X points backward.
                0.5 * sin(second * 2.0),
                0.2 * knownAcceleration + 0.3 * cos(second) });
        }
    }

    AxisCalibration known = calibrateLongitudinalAxis(accel, gps);
    bool directionPass = known.selectedAxis == 0 && known.sign == -1;
    cout << (directionPass ? "PASS" : "FAIL")
         << ": Known negative X-axis calibration\n";

    vector<GpsSpeedReading> insufficient = { {0.0, 50.0}, {1.0, 52.0} };
    AxisCalibration missing = calibrateLongitudinalAxis(accel, insufficient);
    bool insufficientPass = missing.selectedAxis == -1;
    cout << (insufficientPass ? "PASS" : "FAIL")
         << ": Insufficient GPS data gives no calibration\n";

    return directionPass && insufficientPass;
}

bool runCalibratedSwitchTests() {
    AxisCalibration reversed;
    reversed.selectedAxis = 0;
    reversed.sign = -1;
    vector<AccelXYZ> simulated;
    // Two deceleration -> acceleration transitions; X is reversed.
    for (int i = 0; i <= 300; ++i) {
        double t = i * 0.02;
        double longitudinal = 0.0;
        if ((t >= 0.5 && t <= 1.2) || (t >= 3.2 && t <= 3.9))
            longitudinal = -1.0;
        if ((t >= 1.7 && t <= 2.4) || (t >= 4.4 && t <= 5.1))
            longitudinal = 1.0;
        simulated.push_back({ t, -longitudinal, 0.0, 0.0 });
    }
    auto samples = smoothLongitudinalAcceleration(simulated, reversed);
    auto events = detectContinuousEvents(samples);
    bool twoSwitches = countRapidBrakeAccelSwitches(events) == 2;
    cout << (twoSwitches ? "PASS" : "FAIL")
         << ": Two rapid brake-to-accelerate switches with reversed X\n";

    bool signedEvents = events.size() == 4 &&
        events[0].type == MotionType::Braking &&
        events[1].type == MotionType::Accelerating;
    cout << (signedEvents ? "PASS" : "FAIL")
         << ": Signed and smoothed events preserve correct order\n";

    vector<MotionEvent> single = { {MotionType::Accelerating, 0.0, 1.0} };
    bool isolated = countRapidBrakeAccelSwitches(single) == 0;
    cout << (isolated ? "PASS" : "FAIL")
         << ": An isolated acceleration does not count as switching\n";

    vector<MotionEvent> separated = {
        {MotionType::Braking, 0.0, 0.5},
        {MotionType::Accelerating, 4.0, 4.6}
    };
    bool longGap = countRapidBrakeAccelSwitches(separated) == 0;
    cout << (longGap ? "PASS" : "FAIL")
         << ": Events more than two seconds apart are not rapid\n";

    return twoSwitches && signedEvents && isolated && longGap;
}

bool runWindowWarningTests() {
    int passed = 0;
    auto check = [&](bool condition, const char* title) {
        cout << (condition ? "PASS: " : "FAIL: ") << title << "\n";
        if (condition) ++passed;
    };

    vector<MotionEvent> events = {
        {MotionType::Braking, 2.0, 3.0},
        {MotionType::Accelerating, 3.5, 4.5},
        {MotionType::Braking, 10.0, 11.0},
        {MotionType::Accelerating, 12.0, 13.0},
        {MotionType::Braking, 31.0, 32.0},
        {MotionType::Accelerating, 32.5, 33.5}
    };
    vector<GpsSpeedReading> highway;
    vector<GpsSpeedReading> congestion;
    for (int s = 0; s <= 90; ++s) {
        highway.push_back({static_cast<double>(s), 75.0});
        congestion.push_back({static_cast<double>(s), 20.0});
    }
    auto windows = buildSwitchWindows(events, highway);
    check(windows.size() == 3 && windows[0].rapidSwitches == 2 &&
          windows[1].rapidSwitches == 1 && windows[2].rapidSwitches == 0,
          "Switches assigned to the correct 30-second windows");
    check(windows[0].sufficientGps && windows[0].sustainedHighSpeed,
          "Sustained highway speed recognized");
    auto lowSpeed = buildSwitchWindows(events, congestion);
    check(!lowSpeed[0].sustainedHighSpeed && lowSpeed[0].rapidSwitches == 2,
          "Traffic switches measured but speed gate blocks warning");

    vector<GpsSpeedReading> sparse = {{0, 80}, {1, 80}, {29, 80}, {90, 80}};
    auto gaps = buildSwitchWindows(events, sparse);
    check(!gaps.empty() && !gaps[0].sufficientGps &&
          !gaps[0].sustainedHighSpeed,
          "Sparse GPS measurements cannot establish high-speed context");

    SwitchWindow negativeA;
    negativeA.rapidSwitches = 1;
    SwitchWindow negativeB;
    negativeB.rapidSwitches = 3;
    SwitchWindow positive;
    positive.rapidSwitches = 4;
    positive.sustainedHighSpeed = true;
    vector<SwitchWindow> trafficA = {negativeA};
    vector<SwitchWindow> trafficB = {negativeB};
    vector<SwitchWindow> simulated = {positive, positive};
    auto reference = deriveTrafficSwitchReference(trafficA, trafficB, simulated);
    check(reference.usable && reference.trafficMaximum == 3 &&
          reference.requiredSwitches == 4,
          "Reference threshold exceeds BOTH traffic records");
    check(reference.distinguishable && reference.supportingPositiveWindows == 2 &&
          isPossibleTailgatingWindow(positive, reference),
          "Repeated positive windows support a provisional warning");
    check(!isPossibleTailgatingWindow(negativeB, reference) &&
          !isPossibleTailgatingWindow(lowSpeed[0], reference),
          "Traffic and isolated lower-speed patterns do not trigger warnings");

    auto tooSimilar = deriveTrafficSwitchReference(
        trafficA, {positive}, simulated);
    check(!tooSimilar.distinguishable &&
          !isPossibleTailgatingWindow(positive, tooSimilar),
          "Indistinguishable references suppress warnings");
    auto missing = deriveTrafficSwitchReference({}, trafficB, simulated);
    check(!missing.usable && !isPossibleTailgatingWindow(positive, missing),
          "Missing traffic reference suppresses warnings");

    cout << "30-second window tests: " << passed << "/9 passed\n";
    return passed == 9;
}

bool runManeuverGroupingTests() {
    int passed = 0;
    auto check = [&](bool condition, const char* title) {
        cout << (condition ? "PASS: " : "FAIL: ") << title << "\n";
        if (condition) ++passed;
    };
    const double threshold = 6.0;

    // Builds a 100 Hz signal of quiet readings with given above-threshold times.
    auto makeSignal = [](double duration, vector<pair<double, double>> peaks) {
        vector<MagnitudeSample> samples;
        for (int i = 0; i <= static_cast<int>(duration * 100); ++i) {
            double t = i / 100.0;
            double value = 1.0;
            for (const auto& p : peaks)
                if (fabs(p.first - t) < 0.001) value = p.second;
            samples.push_back({t, value});
        }
        return samples;
    };

    check(groupExceedances(makeSignal(5.0, {}), threshold).empty(),
          "No readings above threshold = no maneuvers");

    check(groupExceedances(makeSignal(5.0, {{2.0, 6.0}}), threshold).empty(),
          "Reading equal to the threshold is not counted");

    auto single = groupExceedances(makeSignal(5.0, {{2.0, 9.0}}), threshold);
    check(single.size() == 1 && single[0].readings == 1 &&
          single[0].startTime == single[0].endTime,
          "Single reading = one maneuver with one reading");

    auto close = groupExceedances(
        makeSignal(5.0, {{1.0, 7.0}, {1.01, 12.0}, {1.6, 8.0}}), threshold);
    check(close.size() == 1 && close[0].readings == 3 &&
          fabs(close[0].startTime - 1.0) < 1e-9 &&
          fabs(close[0].endTime - 1.6) < 1e-9 &&
          fabs(close[0].peakMagnitude - 12.0) < 1e-9 &&
          fabs(close[0].peakTime - 1.01) < 1e-9,
          "Readings within 1 s are grouped, with correct start/end/peak");

    auto apart = groupExceedances(
        makeSignal(8.0, {{1.0, 7.0}, {4.0, 7.0}}), threshold);
    check(apart.size() == 2,
          "Readings 3 s apart are separate maneuvers");

    auto widerGap = groupExceedances(
        makeSignal(8.0, {{1.0, 7.0}, {4.0, 7.0}}), threshold, 5.0);
    check(widerGap.size() == 1 && widerGap[0].readings == 2,
          "A larger grouping gap merges them");

    // 0.5 s of missing samples between two readings that are 0.6 s apart.
    vector<MagnitudeSample> dropout = {
        {0.00, 1.0}, {0.10, 7.0}, {0.20, 1.0},
        {0.70, 1.0}, {0.80, 7.0}, {0.90, 1.0}
    };
    check(groupExceedances(dropout, threshold).size() == 2,
          "Maneuvers are not joined across a recording gap");

    cout << "Maneuver grouping tests: " << passed << "/7 passed\n";
    return passed == 7;
}

bool runReaderTests() {
    int passed = 0;
    auto check = [&](bool condition, const char* title) {
        cout << (condition ? "PASS: " : "FAIL: ") << title << "\n";
        if (condition) ++passed;
    };

    AccelerationReader missing;
    check(!missing.read("this_file_does_not_exist.csv"),
          "Missing file is reported as unreadable");

    const string accelFile = "test_reader_accel.csv";
    {
        ofstream file(accelFile);
        file << "time,x,y,z\n"
                "0.00,1,2,3\n"
                "0.05,1,2,3\n"
                "0.01,1,2,3\n"      // timestamp goes backwards
                "0.06,abc,2,3\n"    // text instead of a number
                "0.07,NaN,2,3\n"    // not a finite number
                "0.08,1,2\n"        // missing column
                "0.09,4,5,6\n";
    }
    AccelerationReader accel;
    accel.read(accelFile);
    check(accel.samples.size() == 3 && accel.skippedRows() == 4 &&
          accel.samples[2].z == 6.0,
          "Invalid and out-of-order rows are skipped, valid rows kept");
    remove(accelFile.c_str());

    const string gpsFile = "test_reader_gps.csv";
    {
        ofstream file(gpsFile);
        file << "time,lat,lon,height,speed\n"
                "0,42,23,400,10\n"
                "1,42,23,400,-1\n"  // negative speed
                "2,42,23,400,20\n";
    }
    GpsReader gps;
    gps.read(gpsFile);
    check(gps.readings.size() == 2 && gps.skippedRows() == 1 &&
          fabs(gps.readings[0].speedKmh - 36.0) < 1e-9,
          "GPS speed converted to km/h; negative speed skipped");
    remove(gpsFile.c_str());

    cout << "CSV reader tests: " << passed << "/3 passed\n";
    return passed == 3;
}

bool runManeuverDirectionTests() {
    int passed = 0;
    auto check = [&](bool condition, const char* title) {
        cout << (condition ? "PASS: " : "FAIL: ") << title << "\n";
        if (condition) ++passed;
    };

    // Forward axis is -X (phone mounted backwards), as in the highway recording.
    AxisCalibration axis;
    axis.selectedAxis = 0;
    axis.sign = -1;

    vector<AccelXYZ> accel = {
        {1.0, 8.0, 1.0, 0.0},    // +X = backwards: hard braking
        {2.0, -8.0, 1.0, 0.0},   // -X = forwards: hard acceleration
        {3.0, 1.0, 0.0, 8.0},    // mostly vertical: a bump
    };
    vector<AggressiveManeuver> maneuvers(3);
    for (int i = 0; i < 3; ++i) {
        maneuvers[i].peakTime = accel[i].time;
        maneuvers[i].peakMagnitude = sqrt(accel[i].x * accel[i].x +
                                          accel[i].y * accel[i].y +
                                          accel[i].z * accel[i].z);
    }
    labelManeuvers(maneuvers, accel, axis);

    check(string(maneuverDirection(maneuvers[0])) == "BRAKING" &&
          fabs(maneuvers[0].peakLongitudinal + 8.0) < 1e-9,
          "Backward peak on the calibrated axis = BRAKING");
    check(string(maneuverDirection(maneuvers[1])) == "ACCELERATION",
          "Forward peak on the calibrated axis = ACCELERATION");
    check(string(maneuverDirection(maneuvers[2])) == "OTHER",
          "Peak mostly off the driving axis = OTHER");

    AxisCalibration inconclusive;  // selectedAxis = -1
    vector<AggressiveManeuver> unlabeled(1);
    unlabeled[0].peakTime = 1.0;
    unlabeled[0].peakMagnitude = 8.0;
    labelManeuvers(unlabeled, accel, inconclusive);
    check(string(maneuverDirection(unlabeled[0])) == "OTHER",
          "Without a calibrated axis nothing is labelled braking/acceleration");

    cout << "Maneuver direction tests: " << passed << "/4 passed\n";
    return passed == 4;
}

int main() {
    cout << "=== CSV READER TESTS ===\n";
    bool readersPassed = runReaderTests();

    cout << "\n=== MOTION EVENT TESTS ===\n";
    bool motionPassed = runDetectorTests();

    cout << "\n=== AXIS CALIBRATION TESTS ===\n";
    bool calibrationPassed = runAxisCalibrationTests();

    cout << "\n=== RAPID SWITCH TESTS ===\n";
    bool switchPassed = runCalibratedSwitchTests();

    cout << "\n=== GPS + TRAFFIC WINDOW TESTS ===\n";
    bool windowPassed = runWindowWarningTests();

    cout << "\n=== AGGRESSIVE MANEUVER GROUPING TESTS ===\n";
    bool groupingPassed = runManeuverGroupingTests();

    cout << "\n=== MANEUVER DIRECTION TESTS ===\n";
    bool directionPassed = runManeuverDirectionTests();

    if (readersPassed && motionPassed && calibrationPassed && switchPassed &&
        windowPassed && groupingPassed && directionPassed) {
        cout << "\nAll 34 unit tests passed.\n";
        return 0;
    }

    cerr << "\nOne or more unit tests FAILED.\n";
    return 1;
}
