#include "DrivingAnalysis.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <filesystem>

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
    if (!file.is_open()) {
        cerr << "Cannot open Kaggle reference file: " << testFile << "\n";
        return -1.0;
    }
    string line, val, classification;
    double maxAccel = 0.0, x, y, z, magnitude;
    int normalRows = 0;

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
            ++normalRows;
            magnitude = sqrt((x * x) + (y * y) + (z * z));
            if (magnitude > maxAccel) {
                maxAccel = magnitude;
            }
        }
    }
    if (normalRows == 0) {
        cerr << "No NORMAL records found in " << testFile << "\n";
        return -1.0;
    }
    return maxAccel;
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



// ---------------------------------------------------------------------------
// CSV readers

bool CsvReader::read(const string& fileName) {
    clear();
    skipped = 0;
    ifstream file(fileName);
    if (!file.is_open()) {
        cerr << "Cannot open file: " << fileName << "\n";
        return false;
    }

    string line;
    getline(file, line);  // Skip the header.
    while (getline(file, line)) {
        vector<string> fields;
        stringstream ss(line);
        string field;
        while (getline(ss, field, ','))
            fields.push_back(field);
        if (!parseRow(fields))
            ++skipped;
    }
    return true;
}

// Converts text to a finite number. Values such as "NaN" are rejected.
bool CsvReader::parseNumber(const string& text, double& result) {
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

bool AccelerationReader::parseRow(const vector<string>& fields) {
    double v[4];
    if (fields.size() < 4)
        return false;
    for (int i = 0; i < 4; ++i)
        if (!parseNumber(fields[i], v[i]))
            return false;
    if (!samples.empty() && v[0] <= samples.back().time)
        return false;
    samples.push_back({ v[0], v[1], v[2], v[3] });
    return true;
}

bool GpsReader::parseRow(const vector<string>& fields) {
    double time = 0.0, speedMs = 0.0;
    if (fields.size() < 5 ||
        !parseNumber(fields[0], time) || !parseNumber(fields[4], speedMs) ||
        time < 0.0 || speedMs < 0.0 ||
        (!readings.empty() && time <= readings.back().time))
        return false;
    readings.push_back({ time, speedMs * 3.6 });  // m/s -> km/h
    return true;
}

bool MagnitudeReader::parseRow(const vector<string>& fields) {
    double time = 0.0, magnitude = 0.0;
    if (fields.size() < 5 ||
        !parseNumber(fields[0], time) || !parseNumber(fields[4], magnitude) ||
        magnitude < 0.0 ||
        (!samples.empty() && time <= samples.back().time))
        return false;
    samples.push_back({ time, magnitude });
    return true;
}

// Group readings above the threshold into maneuvers.
// A reading joins the current maneuver if it comes within maxMergeGap seconds
// of that maneuver's last above-threshold reading. A gap between two
// consecutive samples larger than maximumSampleGap means data is missing,
// so the current maneuver is closed and never joined across the gap.
// Single pass over the samples: O(N) time.
vector<AggressiveManeuver> groupExceedances(
    const vector<MagnitudeSample>& samples,
    double threshold, double maxMergeGap, double maximumSampleGap)
{
    vector<AggressiveManeuver> maneuvers;
    bool open = false;
    AggressiveManeuver current;

    for (size_t i = 0; i < samples.size(); ++i) {
        const MagnitudeSample& s = samples[i];

        // Recording dropout: close the open maneuver.
        if (open && i > 0 &&
            s.time - samples[i - 1].time > maximumSampleGap) {
            maneuvers.push_back(current);
            open = false;
        }

        if (s.magnitude <= threshold)
            continue;

        if (open && s.time - current.endTime <= maxMergeGap) {
            // Same maneuver: extend it.
            current.endTime = s.time;
            ++current.readings;
            if (s.magnitude > current.peakMagnitude) {
                current.peakMagnitude = s.magnitude;
                current.peakTime = s.time;
            }
        }
        else {
            // Too far from the previous reading: start a new maneuver.
            if (open)
                maneuvers.push_back(current);
            current = { s.time, s.time, s.time, s.magnitude, 1 };
            open = true;
        }
    }

    if (open)
        maneuvers.push_back(current);
    return maneuvers;
}

// ---------------------------------------------------------------------------
// CSV results for Visualization.py, so the plots show exactly what was detected.
static const string resultsFolder = "results";

static ofstream openResultFile(const string& name) {
    filesystem::create_directories(resultsFolder);
    ofstream file(resultsFolder + "/" + name);
    if (!file.is_open())
        cerr << "Cannot write " << resultsFolder << "/" << name << "\n";
    file << fixed << setprecision(3);
    return file;
}

static void exportManeuvers(const string& name,
                            const vector<AggressiveManeuver>& maneuvers,
                            double threshold, bool labelled) {
    ofstream file = openResultFile(name + "_maneuvers.csv");
    file << "start_s,end_s,peak_time_s,peak_m_s2,readings,forward_m_s2,type,threshold_m_s2\n";
    for (const AggressiveManeuver& m : maneuvers)
        file << m.startTime << "," << m.endTime << "," << m.peakTime << ","
             << m.peakMagnitude << "," << m.readings << "," << m.peakLongitudinal << ","
             << (labelled ? maneuverDirection(m) : "UNLABELLED") << ","
             << threshold << "\n";
}

// Prints the summary and table shared by both aggressive-driving reports.
static void printManeuverReport(const vector<MagnitudeSample>& samples, int skipped,
                                double threshold, double maxMergeGap,
                                const vector<AggressiveManeuver>& maneuvers,
                                bool showDirection) {
    int aboveThreshold = 0;
    for (const MagnitudeSample& s : samples)
        if (s.magnitude > threshold)
            ++aboveThreshold;

    int singleReadings = 0;
    for (const AggressiveManeuver& m : maneuvers)
        if (m.readings == 1)
            ++singleReadings;

    cout << "Total records processed: " << samples.size()
         << " (skipped: " << skipped << ")\n";
    cout << "Readings above threshold: " << aboveThreshold << "\n";
    cout << "Grouped into maneuvers (readings <= " << maxMergeGap
         << " s apart): " << maneuvers.size()
         << " (" << singleReadings << " consist of a single reading)\n";

    // Show how the maneuver count depends on the chosen grouping gap.
    cout << "Grouping gap sensitivity:";
    const double gaps[] = { 0.25, 0.5, 1.0, 2.0, 3.0 };
    for (double gap : gaps)
        cout << "  " << gap << " s -> "
             << groupExceedances(samples, threshold, gap).size();
    cout << "\n";

    if (maneuvers.empty())
        return;

    // Maneuvers near the start or end may be the phone being handled.
    const double edgeSeconds = 8.0;
    const double firstTime = samples.front().time;
    const double lastTime = samples.back().time;
    bool anyEdge = false;

    cout << "\n  #   Start (s)    End (s)  Duration (s)  Readings  Peak (m/s^2)"
         << (showDirection ? "  Forward  Type" : "") << "\n";
    for (size_t i = 0; i < maneuvers.size(); ++i) {
        const AggressiveManeuver& m = maneuvers[i];
        bool nearEdge = m.startTime - firstTime < edgeSeconds ||
                        lastTime - m.endTime < edgeSeconds;
        anyEdge = anyEdge || nearEdge;
        cout << fixed << setprecision(2)
             << setw(3) << (i + 1)
             << setw(12) << m.startTime
             << setw(11) << m.endTime
             << setw(14) << (m.endTime - m.startTime)
             << setw(10) << m.readings
             << setw(14) << m.peakMagnitude;
        if (showDirection)
            cout << setw(9) << m.peakLongitudinal << "  " << maneuverDirection(m);
        cout << (nearEdge ? "  *" : "") << "\n";
    }
    cout.unsetf(ios::floatfield);
    cout << setprecision(6);
    if (anyEdge)
        cout << "  * within " << edgeSeconds
             << " s of the recording start/end; may be phone handling.\n";
}


// Report readings above the reference threshold, grouped into maneuvers by time.
void evaluateDrivingData(const string rawFile, double threshold,
                         const string& resultName, double maxMergeGap) {
    MagnitudeReader reader;
    if (!reader.read(rawFile) || reader.samples.empty())
        return;
    vector<AggressiveManeuver> maneuvers =
        groupExceedances(reader.samples, threshold, maxMergeGap);
    printManeuverReport(reader.samples, reader.skippedRows(), threshold,
                        maxMergeGap, maneuvers, false);
    if (!resultName.empty())
        exportManeuvers(resultName, maneuvers, threshold, false);
}

// Stores the signed forward acceleration at each maneuver's peak reading,
// using the GPS-calibrated axis (+ = speeding up, - = slowing down).
void labelManeuvers(vector<AggressiveManeuver>& maneuvers,
                    const vector<AccelXYZ>& accel,
                    const AxisCalibration& axis) {
    if (axis.selectedAxis < 0 || accel.empty())
        return;
    for (AggressiveManeuver& m : maneuvers) {
        // accel is sorted by time, so binary search finds the peak reading.
        auto peak = lower_bound(accel.begin(), accel.end(), m.peakTime,
            [](const AccelXYZ& sample, double time) { return sample.time < time; });
        if (peak == accel.end())
            continue;
        double value = axis.selectedAxis == 0 ? peak->x
                     : axis.selectedAxis == 1 ? peak->y : peak->z;
        m.peakLongitudinal = axis.sign * value;
    }
}

// BRAKING / ACCELERATION if at least minForwardShare of the peak acceleration
// is along the driving direction; otherwise OTHER (bump, turn or phone movement).
const char* maneuverDirection(const AggressiveManeuver& m, double minForwardShare) {
    if (m.peakMagnitude <= 0.0 ||
        fabs(m.peakLongitudinal) < minForwardShare * m.peakMagnitude)
        return "OTHER";
    return m.peakLongitudinal < 0.0 ? "BRAKING" : "ACCELERATION";
}

// Aggressive-maneuver check for a recording that also has GPS, so each
// maneuver can be labelled as braking or acceleration.
void evaluateGpsRecording(const string& label, const string& folder,
                          double threshold, double maxMergeGap) {
    cout << "\n--- " << label << " ---\n";
    AccelerationReader accelReader;
    GpsReader gpsReader;
    if (!accelReader.read("recordings/" + folder + "/Linear Accelerometer.csv") ||
        !gpsReader.read("recordings/" + folder + "/Location.csv") ||
        accelReader.samples.empty())
        return;
    const vector<AccelXYZ>& accel = accelReader.samples;

    AxisCalibration axis = calibrateLongitudinalAxis(accel, gpsReader.readings);
    if (axis.selectedAxis < 0) {
        cout << "Forward axis: INCONCLUSIVE, maneuvers cannot be labelled.\n";
    } else {
        const char* axisNames[] = { "X", "Y", "Z" };
        cout << "Forward axis: " << (axis.sign > 0 ? "+" : "-")
             << axisNames[axis.selectedAxis] << "\n";
    }

    // Total acceleration magnitude, as in the Kaggle threshold.
    vector<MagnitudeSample> samples;
    samples.reserve(accel.size());
    for (const AccelXYZ& a : accel)
        samples.push_back({ a.time, sqrt(a.x * a.x + a.y * a.y + a.z * a.z) });

    vector<AggressiveManeuver> maneuvers =
        groupExceedances(samples, threshold, maxMergeGap);
    labelManeuvers(maneuvers, accel, axis);
    printManeuverReport(samples, accelReader.skippedRows(), threshold,
                        maxMergeGap, maneuvers, axis.selectedAxis >= 0);
    exportManeuvers(folder, maneuvers, threshold, axis.selectedAxis >= 0);
}

// Compare GPS speed changes with mean acceleration in matching time intervals.

AxisCalibration calibrateLongitudinalAxis(
    const vector<AccelXYZ>& accel,
    const vector<GpsSpeedReading>& gps)
{
    AxisCalibration result;
    if (accel.empty() || gps.size() < 2)
        return result;

    double sumGps = 0.0, sumGpsSquared = 0.0;
    double sumAxis[3] = { 0, 0, 0 };
    double sumAxisSquared[3] = { 0, 0, 0 };
    double sumCross[3] = { 0, 0, 0 };
    size_t accelIndex = 0;

    for (size_t i = 1; i < gps.size(); ++i) {
        double startTime = gps[i - 1].time;
        double endTime = gps[i].time;
        double dt = endTime - startTime;
        if (dt <= 0 || dt > 3.0)
            continue;

        // GPS velocity is in km/h here; divide by 3.6 to get m/s.
        double gpsAcceleration =
            (gps[i].speedKmh - gps[i - 1].speedKmh) / (3.6 * dt);

        while (accelIndex < accel.size() && accel[accelIndex].time <= startTime)
            ++accelIndex;

        double axisTotal[3] = { 0, 0, 0 };
        size_t count = 0;
        size_t j = accelIndex;
        while (j < accel.size() && accel[j].time <= endTime) {
            axisTotal[0] += accel[j].x;
            axisTotal[1] += accel[j].y;
            axisTotal[2] += accel[j].z;
            ++count;
            ++j;
        }
        accelIndex = j;

        // Ignore GPS changes that are too small compared with GPS noise.
        if (count < 5 || fabs(gpsAcceleration) < 0.10)
            continue;

        ++result.intervalsUsed;
        sumGps += gpsAcceleration;
        sumGpsSquared += gpsAcceleration * gpsAcceleration;
        for (int axis = 0; axis < 3; ++axis) {
            double meanAxis = axisTotal[axis] / static_cast<double>(count);
            sumAxis[axis] += meanAxis;
            sumAxisSquared[axis] += meanAxis * meanAxis;
            sumCross[axis] += gpsAcceleration * meanAxis;
        }
    }

    // Pearson correlation needs several informative intervals.
    const double n = static_cast<double>(result.intervalsUsed);
    if (result.intervalsUsed < 15)
        return result;

    double gpsVariance = n * sumGpsSquared - sumGps * sumGps;
    if (gpsVariance <= 0)
        return result;

    double bestAbsoluteCorrelation = 0.0;
    for (int axis = 0; axis < 3; ++axis) {
        double axisVariance = n * sumAxisSquared[axis] - sumAxis[axis] * sumAxis[axis];
        if (axisVariance <= 0)
            continue;
        result.correlation[axis] =
            (n * sumCross[axis] - sumGps * sumAxis[axis]) /
            sqrt(gpsVariance * axisVariance);
        double strength = fabs(result.correlation[axis]);
        if (strength > bestAbsoluteCorrelation) {
            bestAbsoluteCorrelation = strength;
            result.selectedAxis = axis;
            result.sign = result.correlation[axis] >= 0 ? 1 : -1;
        }
    }

    // Avoid selecting an axis when there is weak evidence of alignment.
    if (bestAbsoluteCorrelation < 0.25) {
        result.selectedAxis = -1;
        result.sign = 0;
    }
    return result;
}

// Builds a signed longitudinal signal from the GPS-calibrated axis.
// The trailing moving average smooths over 0.25 seconds, without joining data gaps.
vector<MotionSample> smoothLongitudinalAcceleration(
    const vector<AccelXYZ>& accel, const AxisCalibration& calibration,
    double windowSeconds, double maximumSampleGap)
{
    vector<MotionSample> smoothed;
    if (calibration.selectedAxis < 0 || calibration.selectedAxis > 2 ||
        (calibration.sign != 1 && calibration.sign != -1))
        return smoothed;

    smoothed.reserve(accel.size());
    size_t left = 0;
    double sum = 0.0;
    for (size_t right = 0; right < accel.size(); ++right) {
        if (right > 0 &&
            accel[right].time - accel[right - 1].time > maximumSampleGap) {
            left = right;
            sum = 0.0;
        }
        double axisValue = calibration.selectedAxis == 0 ? accel[right].x :
            calibration.selectedAxis == 1 ? accel[right].y : accel[right].z;
        sum += calibration.sign * axisValue;
        while (left < right &&
            accel[right].time - accel[left].time > windowSeconds) {
            double old = calibration.selectedAxis == 0 ? accel[left].x :
                calibration.selectedAxis == 1 ? accel[left].y : accel[left].z;
            sum -= calibration.sign * old;
            ++left;
        }
        smoothed.push_back({ accel[right].time,
            sum / static_cast<double>(right - left + 1) });
    }
    return smoothed;
}

// Reuse the existing tested event detector; split streams at recording gaps.
vector<MotionEvent> detectContinuousEvents(
    const vector<MotionSample>& samples,
    double threshold, double minDuration,
    double maximumSampleGap)
{
    vector<MotionEvent> allEvents;
    size_t start = 0;
    for (size_t i = 1; i <= samples.size(); ++i) {
        bool atEnd = i == samples.size();
        bool gap = !atEnd &&
            samples[i].time - samples[i - 1].time > maximumSampleGap;
        if (!atEnd && !gap) continue;
        if (i > start) {
            vector<MotionSample> chunk(samples.begin() + start,
                                        samples.begin() + i);
            vector<MotionEvent> part = detectMotionEvents(chunk, threshold, minDuration);
            allEvents.insert(allEvents.end(), part.begin(), part.end());
        }
        start = i;
    }
    return allEvents;
}

// Counts consecutive braking -> acceleration changes with short neutral gaps.
// True if 'next' is acceleration starting within maximumGapSeconds after braking 'previous'.
bool isRapidBrakeAccelSwitch(const MotionEvent& previous, const MotionEvent& next,
                             double maximumGapSeconds) {
    double gap = next.startTime - previous.endTime;
    return previous.type == MotionType::Braking &&
           next.type == MotionType::Accelerating &&
           gap >= 0.0 && gap <= maximumGapSeconds;
}

int countRapidBrakeAccelSwitches(
    const vector<MotionEvent>& events, double maximumGapSeconds)
{
    int switches = 0;
    for (size_t i = 1; i < events.size(); ++i)
        if (isRapidBrakeAccelSwitch(events[i - 1], events[i], maximumGapSeconds))
            ++switches;
    return switches;
}

// Windows are anchored to the start of each phyphox recording (t=0).
// Only complete windows are compared. A switch is assigned by the start time
// of the acceleration event after braking. GPS is used only for speed context.
vector<SwitchWindow> buildSwitchWindows(
    const vector<MotionEvent>& events,
    const vector<GpsSpeedReading>& gps,
    double durationSeconds)
{
    vector<SwitchWindow> windows;
    if (gps.size() < 2 || durationSeconds <= 0.0)
        return windows;

    int count = static_cast<int>(gps.back().time / durationSeconds);
    if (count <= 0 || count > 100000) return windows;
    windows.resize(count);
    for (int i = 0; i < count; ++i) {
        windows[i].startTime = i * durationSeconds;
        windows[i].endTime = (i + 1) * durationSeconds;
    }

    for (size_t i = 1; i < events.size(); ++i) {
        double gap = events[i].startTime - events[i - 1].endTime;
        if (events[i - 1].type != MotionType::Braking ||
            events[i].type != MotionType::Accelerating ||
            gap < 0.0 || gap > 2.0) continue;
        int index = static_cast<int>(events[i].startTime / durationSeconds);
        if (events[i].startTime >= 0.0 && index >= 0 && index < count)
            ++windows[index].rapidSwitches;
    }

    size_t gpsIndex = 0;
    for (SwitchWindow& window : windows) {
        while (gpsIndex < gps.size() && gps[gpsIndex].time < window.startTime)
            ++gpsIndex;
        double totalSpeed = 0.0;
        int above50 = 0;
        double firstTime = -1.0, lastTime = -1.0;
        bool excessiveGap = false;
        while (gpsIndex < gps.size() && gps[gpsIndex].time < window.endTime) {
            const auto& point = gps[gpsIndex++];
            if (firstTime < 0.0) firstTime = point.time;
            if (lastTime >= 0.0 && point.time - lastTime > 3.0)
                excessiveGap = true;
            lastTime = point.time;
            totalSpeed += point.speedKmh;
            if (point.speedKmh >= 50.0) ++above50;
            ++window.gpsReadings;
        }
        if (window.gpsReadings == 0) continue;
        window.meanSpeedKmh = totalSpeed / window.gpsReadings;
        window.sufficientGps = window.gpsReadings >= 10 &&
            lastTime - firstTime >= 15.0 && !excessiveGap;
        window.sustainedHighSpeed = window.sufficientGps &&
            window.meanSpeedKmh >= 60.0 &&
            static_cast<double>(above50) / window.gpsReadings >= 0.60;
    }
    return windows;
}

// Learn only the switch count from BOTH low-speed traffic references.
// Speed is deliberately ignored in this pattern comparison; it is a separate gate.
TrafficSwitchReference deriveTrafficSwitchReference(
    const vector<SwitchWindow>& trafficA,
    const vector<SwitchWindow>& trafficB,
    const vector<SwitchWindow>& simulatedTailgating)
{
    TrafficSwitchReference reference;
    if (trafficA.empty() || trafficB.empty() || simulatedTailgating.empty())
        return reference;

    reference.usable = true;
    for (const auto& w : trafficA)
        if (w.rapidSwitches > reference.trafficMaximum)
            reference.trafficMaximum = w.rapidSwitches;
    for (const auto& w : trafficB)
        if (w.rapidSwitches > reference.trafficMaximum)
            reference.trafficMaximum = w.rapidSwitches;

    // At least three switches, strictly more than the traffic maximum.
    reference.requiredSwitches = max(3, reference.trafficMaximum + 1);
    for (const auto& w : simulatedTailgating)
        if (w.sustainedHighSpeed && w.rapidSwitches >= reference.requiredSwitches)
            ++reference.supportingPositiveWindows;

    // Require repeated positive-reference support, not a single unusual window.
    reference.distinguishable = reference.supportingPositiveWindows >= 2;
    return reference;
}

bool isPossibleTailgatingWindow(
    const SwitchWindow& window, const TrafficSwitchReference& reference)
{
    return reference.usable && reference.distinguishable &&
        window.sustainedHighSpeed &&
        window.rapidSwitches >= reference.requiredSwitches;
}

// ---------------------------------------------------------------------------
// Tailgating analysis

Scenario TailgatingAnalyzer::analyzeRecording(const string& label, const string& folder) {
    Scenario result;
    result.label = label;
    result.folder = folder;
    if (!accelReader.read("recordings/" + folder + "/Linear Accelerometer.csv") ||
        !gpsReader.read("recordings/" + folder + "/Location.csv"))
        return result;
    const vector<AccelXYZ>& accel = accelReader.samples;
    const vector<GpsSpeedReading>& gps = gpsReader.readings;
    if (accel.empty() || gps.size() < 2) return result;

    result.axis = calibrateLongitudinalAxis(accel, gps);
    if (result.axis.selectedAxis < 0) return result;

    auto samples = smoothLongitudinalAcceleration(accel, result.axis);
    auto events = detectContinuousEvents(samples);
    result.events = static_cast<int>(events.size());
    result.switches = countRapidBrakeAccelSwitches(events);
    result.windows = buildSwitchWindows(events, gps);
    result.motionEvents = events;
    result.ready = !result.windows.empty();
    return result;
}

// Writes <folder>_windows.csv and <folder>_events.csv for Visualization.py.
void TailgatingAnalyzer::exportScenario(const Scenario& scenario,
                                        const TrafficSwitchReference& rule) const {
    if (!scenario.ready)
        return;

    ofstream windows = openResultFile(scenario.folder + "_windows.csv");
    windows << "start_s,end_s,rapid_switches,gps_readings,mean_speed_kmh,"
               "sustained_high_speed,warning,required_switches\n";
    for (const SwitchWindow& w : scenario.windows)
        windows << w.startTime << "," << w.endTime << "," << w.rapidSwitches << ","
                << w.gpsReadings << "," << w.meanSpeedKmh << ","
                << (w.sustainedHighSpeed ? 1 : 0) << ","
                << (isPossibleTailgatingWindow(w, rule) ? 1 : 0) << ","
                << (rule.usable ? rule.requiredSwitches : 0) << "\n";

    ofstream events = openResultFile(scenario.folder + "_events.csv");
    events << "type,start_s,end_s,rapid_switch\n";
    const vector<MotionEvent>& list = scenario.motionEvents;
    for (size_t i = 0; i < list.size(); ++i) {
        bool rapid = i > 0 && isRapidBrakeAccelSwitch(list[i - 1], list[i]);
        events << (list[i].type == MotionType::Braking ? "BRAKING" : "ACCELERATION")
               << "," << list[i].startTime << "," << list[i].endTime << ","
               << (rapid ? 1 : 0) << "\n";
    }
}

void TailgatingAnalyzer::printScenario(const Scenario& scenario,
                                       const TrafficSwitchReference& rule) const {
    cout << "\n--- " << scenario.label << " ---\n";
    if (!scenario.ready) {
        cout << "INCONCLUSIVE: missing data or unreliable axis calibration.\n";
        return;
    }
    const char* axisNames[] = { "X", "Y", "Z" };
    cout << "Candidate axis: " << (scenario.axis.sign > 0 ? "+" : "-")
         << axisNames[scenario.axis.selectedAxis] << "; motion events: "
         << scenario.events << "; rapid brake->accel switches: "
         << scenario.switches << "\n";

    int warnings = 0;
    int strongest = 0;
    const SwitchWindow* peak = nullptr;
    for (const auto& w : scenario.windows) {
        if (w.rapidSwitches > strongest) {
            strongest = w.rapidSwitches;
            peak = &w;
        }
        if (!w.sustainedHighSpeed || w.rapidSwitches < rule.requiredSwitches ||
            !rule.usable) continue;
        if (isPossibleTailgatingWindow(w, rule)) {
            ++warnings;
            cout << "POSSIBLE_TAILGATING_PATTERN: " << w.startTime << "-"
                 << w.endTime << " s, " << w.rapidSwitches << " switches, mean "
                 << w.meanSpeedKmh << " km/h\n";
        } else {
            cout << "RAPID_SWITCHING_AT_SPEED (reference inconclusive): "
                 << w.startTime << "-" << w.endTime << " s\n";
        }
    }
    if (peak)
        cout << "Peak 30-s switching: " << strongest << " ("
             << peak->startTime << "-" << peak->endTime << " s)\n";
    cout << "Warning windows: " << warnings << "\n";
}
void TailgatingAnalyzer::run() {
    const Scenario traffic = analyzeRecording("Original traffic reference", "traffic");
    const Scenario additional = analyzeRecording("Additional traffic reference", "traffic_extra");
    const Scenario simulated = analyzeRecording("Simulated tailgating reference", "highway");
    const Scenario mixed = analyzeRecording("Mixed, unannotated recording", "mixed");

    TrafficSwitchReference rule;
    if (traffic.ready && additional.ready && simulated.ready)
        rule = deriveTrafficSwitchReference(
            traffic.windows, additional.windows, simulated.windows);

    cout << "\n=== COMBINED ACCELERATION + GPS ANALYSIS ===\n";
    if (!rule.usable) {
        cout << "Traffic comparison: INCONCLUSIVE (reference file missing).\n";
    } else {
        cout << "Traffic maximum switches / 30 s: " << rule.trafficMaximum << "\n"
             << "Candidate threshold (strictly above traffic): "
             << rule.requiredSwitches << "\n"
             << "Simulated high-speed windows meeting threshold: "
             << rule.supportingPositiveWindows << "\n"
             << "Reference comparison: "
             << (rule.distinguishable ? "PRELIMINARILY DISTINGUISHABLE" : "INCONCLUSIVE")
             << "\n";
    }
    printScenario(traffic, rule);
    printScenario(additional, rule);
    printScenario(simulated, rule);
    printScenario(mixed, rule);
    for (const Scenario* scenario : { &traffic, &additional, &simulated, &mixed })
        exportScenario(*scenario, rule);
    cout << "\nWarnings indicate switching patterns at speed, not measured "
            "following distance or confirmed tailgating.\n";
}
