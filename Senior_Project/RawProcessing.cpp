#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>

using namespace std;
// Convert a string to a double, returning 0.0 for invalid input.
double safe_stod(string val) {
    double number = 0.0;
    stringstream x(val);
    x >> number;
    return number;
}

double SafeThreshold(const string testFile) {
    ifstream file(testFile);
    string line, val, classification;
    double maxAccel = 0.0, x, y, z, magnitude;

    getline(file, line);

    while (getline(file, line)) {
        stringstream ss(line);
        getline(ss, val, ','); x = safe_stod(val);
        getline(ss, val, ','); y = safe_stod(val);
        getline(ss, val, ','); z = safe_stod(val);

        for (int i = 0; i < 3; i++) {
            getline(ss, val, ',');
        }
        getline(ss, classification, ',');

        if (classification.find("NORMAL") != string::npos) {
            magnitude = sqrt((x * x) + (y * y) + (z * z));
            if (magnitude > maxAccel) {
                maxAccel = magnitude;
            }
        }
    }
    return maxAccel;
}
// Evaluate the driving data against a threshold for aggressive events.
void evaluateDrivingData(const string rawFile, double threshold) {
    ifstream file(rawFile);
    string line, val;
    double absolute_accel;
    int total = 0, aggressive = 0;

    getline(file, line);

    while (getline(file, line)) {
        stringstream ss(line);
        for (int i = 0; i < 4; i++) {
            getline(ss, val, ',');
        }

        getline(ss, val, ',');
        absolute_accel = safe_stod(val);

        if (absolute_accel > threshold) {
            aggressive++;
        }
        total++;
    }

    cout << "Total records processed: " << total << "\n";
    cout << "Aggressive events detected: " << aggressive << "\n";
}

// Inspect the acceleration axes to determine the range of values.
void inspectAccelerationAxes(const string& rawFile) {
    ifstream file(rawFile);

    if (!file.is_open()) {
        cout << "Cannot open file: " << rawFile << "\n";
        return;
    }

    string line;
    getline(file, line);

    cout << "\nCSV columns: " << line << "\n";

    double minA[3] = { 0, 0, 0 };
    double maxA[3] = { 0, 0, 0 };
    int valid = 0, skipped = 0;

    while (getline(file, line)) {
        stringstream ss(line);
        string fields[4];
        bool complete = true;

        for (int i = 0; i < 4; i++) {
            if (!getline(ss, fields[i], ',')) {
                complete = false;
                break;
            }
        }

        if (!complete) {
            skipped++;
            continue;
        }

        double a[3];

        try {
            for (int i = 0; i < 3; i++) {
                a[i] = stod(fields[i + 1]);
                if (!isfinite(a[i])) {
                    complete = false;
                }
            }
        }
        catch (...) {
            complete = false;
        }

        if (!complete) {
            skipped++;
            continue;
        }

        for (int i = 0; i < 3; i++) {
            if (valid == 0) {
                minA[i] = maxA[i] = a[i];
            }
            else {
                if (a[i] < minA[i]) minA[i] = a[i];
                if (a[i] > maxA[i]) maxA[i] = a[i];
            }
        }

        valid++;
    }

    cout << "Valid readings: " << valid << "\n";
    cout << "Skipped readings: " << skipped << "\n";

    const char* names[3] = { "X", "Y", "Z" };

    for (int i = 0; i < 3; i++) {
        cout << names[i] << " axis: "
            << "min = " << minA[i]
            << ", max = " << maxA[i] << "\n";
    }
}


enum class MotionType {
    Neutral,
    Accelerating,
    Braking
};

struct MotionSample {
    double time;
    double longitudinalAcceleration;
};

struct MotionEvent {
    MotionType type;
    double startTime;
    double endTime;
};

// Determine the movement type using signed acceleration.
MotionType classifyMotion(double acceleration, double threshold) {
    if (acceleration > threshold)
        return MotionType::Accelerating;

    if (acceleration < -threshold)
        return MotionType::Braking;

    return MotionType::Neutral;
}

// Identify periods of acceleration or braking.
vector<MotionEvent> detectMotionEvents(
    const vector<MotionSample>& samples,
    double threshold,
    double minDuration)
{
    vector<MotionEvent> events;

    MotionType current = MotionType::Neutral;
    double start = 0.0;
    double last = 0.0;

    auto finishEvent = [&]() {
        if (current != MotionType::Neutral &&
            last - start >= minDuration) {
            events.push_back({ current, start, last });
        }
        };

    for (const MotionSample& sample : samples) {
        MotionType next = classifyMotion(
            sample.longitudinalAcceleration, threshold
        );

        if (next != current) {
            finishEvent();
            current = next;
            start = sample.time;
        }

        last = sample.time;
    }

    finishEvent();
    return events;
}

// Count acceleration events followed by braking.
int countAccelBrakePairs(
    const vector<MotionEvent>& events,
    double maxGap)
{
    int pairs = 0;

    for (size_t i = 1; i < events.size(); ++i) {
        if (events[i - 1].type == MotionType::Accelerating &&
            events[i].type == MotionType::Braking &&
            events[i].startTime >= events[i - 1].endTime &&
            events[i].startTime - events[i - 1].endTime <= maxGap) {
            pairs++;
        }
    }

    return pairs;
}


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

struct SequenceEvent {
    int type;  // +1 = accelerating; -1 = braking
    double start;
    double end;
};

void analyzeAccelBrakeSequences(const string& fileName) {
    ifstream file(fileName);
    if (!file.is_open()) {
        cout << "Cannot open " << fileName << "\n";
        return;
    }

    // The export is: Time (s), X (m/s^2), Y (m/s^2), Z (m/s^2).
    // For a flat phone with its top facing forward, Y is the
    // candidate longitudinal axis. Its sign still needs calibration.
    struct Reading { double time, y; };
    vector<Reading> readings;
    string line;
    getline(file, line);  // header
    int skipped = 0;

    while (getline(file, line)) {
        stringstream ss(line);
        double t, x, y, z;
        char c1, c2, c3;
        if (!(ss >> t >> c1 >> x >> c2 >> y >> c3 >> z) ||
            c1 != ',' || c2 != ',' || c3 != ',' ||
            !isfinite(t) || !isfinite(y) ||
            (!readings.empty() && t <= readings.back().time)) {
            ++skipped;
            continue;
        }
        readings.push_back({ t, y });
    }

    if (readings.empty()) {
        cout << "No usable acceleration records.\n";
        return;
    }

    // Trailing 0.25-second moving average removes brief sensor spikes.
    vector<Reading> smoothed;
    size_t left = 0;
    double sum = 0;
    for (size_t right = 0; right < readings.size(); ++right) {
        sum += readings[right].y;
        while (readings[right].time - readings[left].time > 0.25) {
            sum -= readings[left].y;
            ++left;
        }
        smoothed.push_back({ readings[right].time,
                            sum / static_cast<double>(right - left + 1) });
    }

    const double threshold = 1.5;  // m/s^2, provisional
    const double minDuration = 0.4; // seconds, provisional
    const double maxGap = 8.0;      // seconds between events
    const double maxSampleGap = 0.2; // detect breaks in recording

    vector<SequenceEvent> events;
    int state = 0;   // +1 acceleration, -1 braking, 0 neutral
    double start = 0, last = 0;

    auto closeEvent = [&]() {
        if (state != 0 && last - start >= minDuration)
            events.push_back({ state, start, last });
        };

    for (size_t i = 0; i < smoothed.size(); ++i) {
        const auto& sample = smoothed[i];
        int next = sample.y > threshold ? 1 :
            sample.y < -threshold ? -1 : 0;

        bool gap = i > 0 &&
            sample.time - smoothed[i - 1].time > maxSampleGap;
        if (gap) {
            closeEvent();
            state = 0;
        }

        if (next != state) {
            closeEvent();
            state = next;
            start = sample.time;
        }
        last = sample.time;
    }
    closeEvent();

    int accelerating = 0, braking = 0, accelBrakePairs = 0;
    for (const auto& e : events) {
        if (e.type == 1) ++accelerating;
        else ++braking;
    }

    // Count acceleration followed by braking.
    for (size_t i = 1; i < events.size(); ++i) {
        double gap = events[i].start - events[i - 1].end;

        if (events[i - 1].type == 1 &&
            events[i].type == -1 &&
            gap >= 0 && gap <= maxGap) {
            ++accelBrakePairs;
        }
    }

    // Find repeated alternating acceleration/braking sequences.
    int repeatedSequences = 0;
    size_t sequenceStart = 0;

    for (size_t i = 1; i <= events.size(); ++i) {
        bool continues = i < events.size() &&
            events[i].type != events[i - 1].type &&
            events[i].start >= events[i - 1].end &&
            events[i].start - events[i - 1].end <= maxGap;

        if (!continues) {
            if (i - sequenceStart >= 4) {
                ++repeatedSequences;

                cout << "Repeated sequence: "
                    << events[sequenceStart].start
                    << " - "
                    << events[i - 1].end
                    << " s ("
                    << i - sequenceStart
                    << " events)\n";
            }

            sequenceStart = i;
        }
    }

    cout << "\n--- Acceleration / Braking analysis ---\n";
    cout << "Usable samples: " << readings.size() << "\n";
    cout << "Skipped samples: " << skipped << "\n";
    cout << "Acceleration events: " << accelerating << "\n";
    cout << "Braking events: " << braking << "\n";
    cout << "Acceleration -> braking pairs: "
        << accelBrakePairs << "\n";
    cout << "Repeated alternating sequences: "
        << repeatedSequences << "\n";
}
struct GpsSpeedReading {
    double time;
    double speedKmh;
};

// Converts text to a finite number. Values such as "NaN" are rejected.
bool parseGpsNumber(const string& text, double& result) {
    try {
        size_t charactersRead = 0;
        result = stod(text, &charactersRead);
        return isfinite(result) &&
            text.find_first_not_of(" \t\r\n", charactersRead) == string::npos;
    }
    catch (...) {
        return false;
    }
}

vector<GpsSpeedReading> loadGpsSpeed(const string& fileName, int& skipped) {
    vector<GpsSpeedReading> readings;
    skipped = 0;

    ifstream file(fileName);
    if (!file.is_open()) {
        cout << "Cannot open GPS file: " << fileName << "\n";
        return readings;
    }
string line;
getline(file, line);

while (getline(file, line)) {
    stringstream ss(line);
    string field;
    vector<string> columns;

    while (getline(ss, field, ',')) {
        columns.push_back(field);
    }


    if (columns.size() < 5) {
        ++skipped;
        continue;
    }

    double time = 0.0;
    double speedMs = 0.0;

    if (!parseGpsNumber(columns[0], time) ||
        !parseGpsNumber(columns[4], speedMs) ||
        time < 0.0 || speedMs < 0.0 ||
        (!readings.empty() && time <= readings.back().time)) {
        ++skipped;
        continue;
    }

    readings.push_back({ time, speedMs * 3.6 }); // m/s -> km/h
}

return readings;
}

void analyzeGpsContext(const string& fileName) {
    int skipped = 0;
    vector<GpsSpeedReading> gps = loadGpsSpeed(fileName, skipped);

    cout << "\n--- GPS Speed Context: " << fileName << " ---\n";
    cout << "Valid GPS speeds: " << gps.size() << "\n";
    cout << "Skipped rows: " << skipped << "\n";

    if (gps.size() < 2) {
        cout << "Not enough valid GPS data.\n";
        return;
    }

    double measuredTime = 0.0;
    double distanceKmhSeconds = 0.0;
    double below15 = 0.0;
    double above60 = 0.0;
    double maximumSpeed = 0.0;
    int nearStopEpisodes = (gps[0].speedKmh < 5.0) ? 1 : 0;

    for (size_t i = 0; i < gps.size(); ++i) {
        if (gps[i].speedKmh > maximumSpeed)
            maximumSpeed = gps[i].speedKmh;

        if (i == 0) continue;

        double dt = gps[i].time - gps[i - 1].time;
        if (dt <= 0.0 || dt > 5.0) continue; // Ignore long GPS gaps.

        double speed = (gps[i - 1].speedKmh + gps[i].speedKmh) / 2.0;
        measuredTime += dt;
        distanceKmhSeconds += speed * dt;

        if (speed < 15.0) below15 += dt;
        if (speed > 60.0) above60 += dt;

        if (gps[i - 1].speedKmh >= 5.0 && gps[i].speedKmh < 5.0)
            ++nearStopEpisodes;
    }

    if (measuredTime == 0.0) {
        cout << "No usable consecutive GPS intervals.\n";
        return;
    }

    double averageSpeed = distanceKmhSeconds / measuredTime;
    double percentLow = 100.0 * below15 / measuredTime;
    double percentHigh = 100.0 * above60 / measuredTime;

    cout << "GPS-covered time: " << measuredTime << " s\n";
    cout << "Time-weighted average speed: " << averageSpeed << " km/h\n";
    cout << "Maximum reported speed: " << maximumSpeed << " km/h\n";
    cout << "Time below 15 km/h: " << percentLow << "%\n";
    cout << "Time above 60 km/h: " << percentHigh << "%\n";
    cout << "Near-stop episodes (<5 km/h): " << nearStopEpisodes << "\n";

    // Preliminary trip-level context, not a driver-safety verdict.
    if (percentLow >= 60.0 && nearStopEpisodes >= 2) {
        cout << "Speed context: predominantly stop-and-go\n";
    }
    else if (percentHigh >= 60.0) {
        cout << "Speed context: predominantly higher-speed driving\n";
    }
    else {
        cout << "Speed context: mixed or inconclusive\n";
    }
}

// ADDITION TO RawProcessing.cpp
// Paste below analyzeGpsContext() and above main().
// Uses GpsSpeedReading and loadGpsSpeed() from gps_context_addition.cpp.
// Requires the standard headers already in the project:
// <iostream>, <string>, <vector>, <cmath>
// No new classes or external libraries.

struct SpeedDipEvent {
    double peakTime;
    double troughTime;
    double recoveryTime;
    double speedDropKmh;
    double speedRecoveryKmh;
};

// A 3-sample median suppresses isolated GPS speed spikes.
// Do not smooth across a GPS data gap greater than 3 seconds.
vector<double> smoothGpsSpeed(const vector<GpsSpeedReading>& gps) {
    vector<double> smooth;
    smooth.reserve(gps.size());

    for (size_t i = 0; i < gps.size(); ++i) {
        double current = gps[i].speedKmh;
        bool hasNeighbors = i > 0 && i + 1 < gps.size() &&
            gps[i].time - gps[i - 1].time <= 3.0 &&
            gps[i + 1].time - gps[i].time <= 3.0;

        if (!hasNeighbors) {
            smooth.push_back(current);
            continue;
        }

        double previous = gps[i - 1].speedKmh;
        double next = gps[i + 1].speedKmh;
        // Median of three, without any additional headers.
        double minimum = std::fmin(previous, std::fmin(current, next));
        double maximum = std::fmax(previous, std::fmax(current, next));
        smooth.push_back(previous + current + next - minimum - maximum);
    }
    return smooth;
}

// Detect peak -> trough -> recovery in the GPS speed signal.
// This detects speed oscillations, NOT following distance or tailgating.
vector<SpeedDipEvent> detectHighSpeedDips(
    const vector<GpsSpeedReading>& gps,
    double minimumSpeedKmh = 50.0,
    double minimumChangeKmh = 6.0,
    double maximumPhaseSeconds = 20.0)
{
    vector<SpeedDipEvent> dips;
    if (gps.size() < 3) return dips;

    vector<double> speed = smoothGpsSpeed(gps);
    size_t peakIndex = 0;
    size_t troughIndex = 0;
    bool tracking = false;
    bool waitingForRecovery = false;

    for (size_t i = 0; i < gps.size(); ++i) {
        bool gpsGap = i > 0 && gps[i].time - gps[i - 1].time > 3.0;

        // Discard incomplete cycles across missing GPS data or low speed.
        if (gpsGap || speed[i] < minimumSpeedKmh) {
            tracking = false;
            waitingForRecovery = false;
        }

        if (speed[i] < minimumSpeedKmh) continue;

        if (!tracking) {
            peakIndex = i;
            tracking = true;
            continue;
        }

        if (!waitingForRecovery) {
            if (speed[i] >= speed[peakIndex]) {
                peakIndex = i;
            }
            else if (speed[peakIndex] - speed[i] >= minimumChangeKmh) {
                double dropDuration = gps[i].time - gps[peakIndex].time;
                if (dropDuration <= maximumPhaseSeconds) {
                    troughIndex = i;
                    waitingForRecovery = true;
                }
                else {
                    peakIndex = i;
                }
            }
        }
        else {
            if (speed[i] < speed[troughIndex]) {
                troughIndex = i;
            }

            double dropDuration = gps[troughIndex].time - gps[peakIndex].time;
            double recoveryDuration = gps[i].time - gps[troughIndex].time;

            if (dropDuration > maximumPhaseSeconds ||
                recoveryDuration > maximumPhaseSeconds) {
                // The change was too gradual for this detector.
                peakIndex = i;
                waitingForRecovery = false;
            }
            else if (speed[i] - speed[troughIndex] >= minimumChangeKmh) {
                dips.push_back({
                    gps[peakIndex].time,
                    gps[troughIndex].time,
                    gps[i].time,
                    speed[peakIndex] - speed[troughIndex],
                    speed[i] - speed[troughIndex]
                });
                peakIndex = i;
                waitingForRecovery = false;
            }
        }
    }

    return dips;
}

// A cluster begins when at least two completed dips occur within 60 seconds.
// Overlapping windows are counted as one cluster.
int countHighSpeedOscillationClusters(
    const vector<SpeedDipEvent>& dips,
    double windowSeconds = 60.0,
    int minimumDips = 2)
{
    if (minimumDips < 2) return 0;

    size_t windowStart = 0;
    int clusters = 0;
    bool inCluster = false;

    for (size_t i = 0; i < dips.size(); ++i) {
        while (windowStart < i &&
            dips[i].recoveryTime - dips[windowStart].recoveryTime > windowSeconds) {
            ++windowStart;
        }

        bool repeated = (i - windowStart + 1) >= static_cast<size_t>(minimumDips);
        if (repeated && !inCluster) ++clusters;
        inCluster = repeated;
    }

    return clusters;
}

void analyzeHighSpeedOscillations(const string& locationFile) {
    int skipped = 0;
    vector<GpsSpeedReading> gps = loadGpsSpeed(locationFile, skipped);
    vector<SpeedDipEvent> dips = detectHighSpeedDips(gps);

    cout << "\n--- High-Speed Oscillation Analysis: " << locationFile << " ---\n";
    cout << "Valid GPS readings: " << gps.size() << "\n";
    int clusters = countHighSpeedOscillationClusters(dips);
    cout << "High-speed drops followed by recovery: " << dips.size() << "\n";
    cout << "Repeated oscillation clusters (2+ dips in 60 s): "
         << clusters << "\n";

    for (size_t i = 0; i < dips.size(); ++i) {
        cout << "Dip " << i + 1 << ": " << dips[i].peakTime
             << " -> " << dips[i].troughTime
             << " -> " << dips[i].recoveryTime
             << " s; drop " << dips[i].speedDropKmh
             << " km/h; recovery " << dips[i].speedRecoveryKmh
             << " km/h\n";
    }

    if (clusters > 0) {
        cout << "Interpretation: repeated higher-speed speed fluctuations "
             << "found. This does NOT prove tailgating.\n";
    }
    else {
        cout << "Interpretation: no repeated higher-speed oscillation "
             << "cluster found.\n";
    }
}

// Synthetic tests are independent of real scenario labels.
bool runHighSpeedOscillationTests() {
    int passed = 0;
    int total = 0;

    auto check = [&](bool works, const char* name) {
        ++total;
        if (works) ++passed;
        cout << (works ? "PASS: " : "FAIL: ") << name << "\n";
    };

    vector<GpsSpeedReading> steady;
    for (int i = 0; i <= 20; ++i)
        steady.push_back({ static_cast<double>(i), 75.0 });
    check(detectHighSpeedDips(steady).empty(), "Steady highway speed");

    vector<GpsSpeedReading> traffic = {
        {0, 0}, {1, 12}, {2, 16}, {3, 7}, {4, 1},
        {5, 9}, {6, 17}, {7, 6}, {8, 0}, {9, 14}
    };
    check(detectHighSpeedDips(traffic).empty(), "Stop-and-go is not high-speed");

    vector<GpsSpeedReading> repeated = {
        {0, 76}, {1, 76}, {2, 75}, {3, 70}, {4, 65},
        {5, 65}, {6, 69}, {7, 74}, {8, 76}, {9, 76},
        {10, 75}, {11, 70}, {12, 64}, {13, 64},
        {14, 69}, {15, 75}, {16, 76}, {17, 76}
    };
    vector<SpeedDipEvent> repeatedDips = detectHighSpeedDips(repeated);
    check(repeatedDips.size() == 2, "Two highway speed dips and recoveries");
    check(countHighSpeedOscillationClusters(repeatedDips) == 1,
          "Two dips make one repeated oscillation cluster");

    vector<GpsSpeedReading> smallChange = {
        {0, 75}, {1, 74}, {2, 73}, {3, 74}, {4, 75}
    };
    check(detectHighSpeedDips(smallChange).empty(), "Small GPS variations ignored");

    vector<GpsSpeedReading> withGap = {
        {0, 76}, {1, 76}, {2, 69}, {3, 66},
        {12, 65}, {13, 71}, {14, 76}
    };
    check(detectHighSpeedDips(withGap).empty(), "GPS gap breaks incomplete cycle");

    cout << "High-speed detector tests: " << passed << "/"
         << total << " passed\n";
    return passed == total;
}


int main() {
    double standard = SafeThreshold("test_motion_data.csv");

    cout << "Normal Threshold limit: "
         << standard << " m/s^2\n";

    evaluateDrivingData("raw_data2.csv", standard);
    inspectAccelerationAxes("raw_data2.csv");

    // Analyse the new phyphox acceleration recording
    cout << "\n=== TRAFFIC RECORDING ===\n";
    analyzeAccelBrakeSequences(
        "recordings/traffic/Linear Accelerometer.csv"
    );

    cout << "\n=== HIGHWAY RECORDING ===\n";
    analyzeAccelBrakeSequences(
        "recordings/highway/Linear Accelerometer.csv"
    );

    cout << "\n=== MIXED RECORDING ===\n";
    analyzeAccelBrakeSequences(
        "recordings/mixed/Linear Accelerometer.csv"
    );

    cout << "\n--- Event Detection Tests ---\n";

    if (!runDetectorTests()) {
        return 1;
    }
    analyzeGpsContext("recordings/traffic/Location.csv");

    analyzeGpsContext("recordings/highway/Location.csv");

    analyzeGpsContext("recordings/mixed/Location.csv");

    cout << "\n=== HIGH-SPEED OSCILLATION DETECTION ===\n";
    analyzeHighSpeedOscillations("recordings/traffic/Location.csv");
    analyzeHighSpeedOscillations("recordings/highway/Location.csv");
    analyzeHighSpeedOscillations("recordings/mixed/Location.csv");

    cout << "\n=== HIGH-SPEED DETECTOR TESTS ===\n";
    if (!runHighSpeedOscillationTests()) {
        return 1;
    }

    cout << "\n=== HIGH-SPEED OSCILLATION DETECTION ===\n";

    analyzeHighSpeedOscillations(
        "recordings/traffic/Location.csv"
    );

    analyzeHighSpeedOscillations(
        "recordings/highway/Location.csv"
    );

    analyzeHighSpeedOscillations(
        "recordings/mixed/Location.csv"
    );

    cout << "\n=== HIGH-SPEED DETECTOR TESTS ===\n";

    if (!runHighSpeedOscillationTests()) {
        return 1;
    }


    return 0;
}

