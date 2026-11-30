#include "DrivingAnalysis.h"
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
// Count acceleration measurements exceeding the reference threshold.
void evaluateDrivingData(const string rawFile, double threshold) {
    ifstream file(rawFile);
    if (!file.is_open()) {
        cerr << "Cannot open acceleration file: " << rawFile << "\n";
        return;
    }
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
    cout << "Readings above threshold: " << aggressive << "\n";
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

// GPS-only speed oscillation prototype retired after changing project scope.
// GPS loading and speed-context analysis remain above.

// Load timestamps and all three linear acceleration axes.

vector<AccelXYZ> loadAccelerationXYZ(const string& fileName, int& skipped) {
    vector<AccelXYZ> samples;
    skipped = 0;
    ifstream file(fileName);
    if (!file.is_open()) {
        cout << "Cannot open acceleration file: " << fileName << "\n";
        return samples;
    }

    string line;
    getline(file, line);  // Skip CSV header.
    while (getline(file, line)) {
        stringstream ss(line);
        string fields[4];
        bool complete = true;
        for (int i = 0; i < 4; ++i) {
            if (!getline(ss, fields[i], ',')) {
                complete = false;
                break;
            }
        }

        double values[4] = { 0, 0, 0, 0 };
        for (int i = 0; complete && i < 4; ++i) {
            if (!parseGpsNumber(fields[i], values[i]))
                complete = false;
        }

        if (!complete ||
            (!samples.empty() && values[0] <= samples.back().time)) {
            ++skipped;
            continue;
        }
        samples.push_back({ values[0], values[1], values[2], values[3] });
    }
    return samples;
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

void printAxisCalibration(const string& accelerationFile, const string& gpsFile) {
    int skippedAccel = 0, skippedGps = 0;
    vector<AccelXYZ> accel = loadAccelerationXYZ(accelerationFile, skippedAccel);
    vector<GpsSpeedReading> gps = loadGpsSpeed(gpsFile, skippedGps);
    AxisCalibration calibration = calibrateLongitudinalAxis(accel, gps);

    cout << "\n--- GPS-based axis calibration: " << accelerationFile << " ---\n";
    cout << "Acceleration samples: " << accel.size()
         << "; skipped: " << skippedAccel << "\n";
    cout << "GPS samples: " << gps.size() << "; skipped: " << skippedGps << "\n";
    cout << "GPS intervals compared: " << calibration.intervalsUsed << "\n";
    cout << "Correlations: X=" << calibration.correlation[0]
         << " Y=" << calibration.correlation[1]
         << " Z=" << calibration.correlation[2] << "\n";

    if (calibration.selectedAxis == -1) {
        cout << "Longitudinal axis: inconclusive\n";
    } else {
        const char* axisNames[] = { "X", "Y", "Z" };
        cout << "Candidate longitudinal axis: "
             << (calibration.sign < 0 ? "-" : "+")
             << axisNames[calibration.selectedAxis] << "\n";
    }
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
int countRapidBrakeAccelSwitches(
    const vector<MotionEvent>& events, double maximumGapSeconds)
{
    int switches = 0;
    for (size_t i = 1; i < events.size(); ++i) {
        double gap = events[i].startTime - events[i - 1].endTime;
        if (events[i - 1].type == MotionType::Braking &&
            events[i].type == MotionType::Accelerating &&
            gap >= 0.0 && gap <= maximumGapSeconds)
            ++switches;
    }
    return switches;
}

// Diagnostic output only. Warning thresholds and the traffic comparison come later.
void analyzeCalibratedAccelBraking(
    const string& accelFile, const string& gpsFile, const string& label)
{
    int skippedAccel = 0, skippedGps = 0;
    vector<AccelXYZ> accel = loadAccelerationXYZ(accelFile, skippedAccel);
    vector<GpsSpeedReading> gps = loadGpsSpeed(gpsFile, skippedGps);
    cout << "\n--- Calibrated motion: " << label << " ---\n";
    cout << "Acceleration readings: " << accel.size() << "; skipped: "
         << skippedAccel << "; GPS: " << gps.size() << "\n";
    AxisCalibration calibration = calibrateLongitudinalAxis(accel, gps);
    if (calibration.selectedAxis == -1) {
        cout << "Axis calibration inconclusive; events not classified.\n";
        return;
    }
    const char* axes[] = { "X", "Y", "Z" };
    cout << "Candidate axis: " << (calibration.sign > 0 ? "+" : "-")
         << axes[calibration.selectedAxis] << " (r="
         << calibration.correlation[calibration.selectedAxis] << ")\n";
    auto samples = smoothLongitudinalAcceleration(accel, calibration);
    auto events = detectContinuousEvents(samples);
    int accelEvents = 0, brakeEvents = 0;
    for (const MotionEvent& e : events) {
        if (e.type == MotionType::Accelerating) ++accelEvents;
        if (e.type == MotionType::Braking) ++brakeEvents;
    }
    cout << "Acceleration events: " << accelEvents << "\n";
    cout << "Braking-like deceleration events: " << brakeEvents << "\n";
    cout << "Rapid brake->accelerate switches (<=2 s): "
         << countRapidBrakeAccelSwitches(events) << "\n";
    cout << "Acceleration->braking switches (<=2 s): "
         << countAccelBrakePairs(events, 2.0) << "\n";
    cout << "Status: pattern measurement only; no tailgating verdict yet.\n";
}

