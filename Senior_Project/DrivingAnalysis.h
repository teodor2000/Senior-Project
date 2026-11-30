#pragma once

#include <string>
#include <vector>

// Data types shared by the driving application and the unit-test executable.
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

struct GpsSpeedReading {
    double time;
    double speedKmh;
};

struct AccelXYZ {
    double time;
    double x;
    double y;
    double z;
};

struct AxisCalibration {
    int selectedAxis = -1; // 0=X, 1=Y, 2=Z; -1=inconclusive
    int sign = 0;          // +1=aligned, -1=reversed
    double correlation[3] = { 0.0, 0.0, 0.0 };
    int intervalsUsed = 0;
};

// Baseline calculations and real-recording analysis.
double SafeThreshold(const std::string testFile);
void evaluateDrivingData(const std::string rawFile, double threshold);
void inspectAccelerationAxes(const std::string& rawFile);

// Reusable algorithms tested using synthetic inputs.
MotionType classifyMotion(double acceleration, double threshold);
std::vector<MotionEvent> detectMotionEvents(
    const std::vector<MotionSample>& samples, double threshold, double minDuration);
int countAccelBrakePairs(const std::vector<MotionEvent>& events, double maxGap);
AxisCalibration calibrateLongitudinalAxis(
    const std::vector<AccelXYZ>& accel,
    const std::vector<GpsSpeedReading>& gps);
std::vector<MotionSample> smoothLongitudinalAcceleration(
    const std::vector<AccelXYZ>& accel,
    const AxisCalibration& calibration,
    double windowSeconds = 0.25,
    double maximumSampleGap = 0.2);
std::vector<MotionEvent> detectContinuousEvents(
    const std::vector<MotionSample>& samples,
    double threshold = 0.30,
    double minDuration = 0.30,
    double maximumSampleGap = 0.2);
int countRapidBrakeAccelSwitches(
    const std::vector<MotionEvent>& events, double maximumGapSeconds = 2.0);

// Fixed 30-second windows: switches are acceleration patterns; GPS supplies speed context.
struct SwitchWindow {
    double startTime = 0.0;
    double endTime = 0.0;
    int rapidSwitches = 0;
    int gpsReadings = 0;
    double meanSpeedKmh = 0.0;
    bool sufficientGps = false;
    bool sustainedHighSpeed = false;
};

struct TrafficSwitchReference {
    int trafficMaximum = 0;
    int requiredSwitches = 0;
    int supportingPositiveWindows = 0;
    bool usable = false;
    bool distinguishable = false;
};

std::vector<SwitchWindow> buildSwitchWindows(
    const std::vector<MotionEvent>& events,
    const std::vector<GpsSpeedReading>& gps,
    double durationSeconds = 30.0);
TrafficSwitchReference deriveTrafficSwitchReference(
    const std::vector<SwitchWindow>& trafficA,
    const std::vector<SwitchWindow>& trafficB,
    const std::vector<SwitchWindow>& simulatedTailgating);
bool isPossibleTailgatingWindow(
    const SwitchWindow& window, const TrafficSwitchReference& reference);
void analyzeDrivingScenarios();
