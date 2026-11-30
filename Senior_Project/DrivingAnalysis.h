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

// One timestamped reading of total (3D) acceleration magnitude.
struct MagnitudeSample {
    double time;
    double magnitude;
};

// Consecutive above-threshold readings that belong to the same maneuver.
struct AggressiveManeuver {
    double startTime = 0.0;   // time of the first reading above the threshold
    double endTime = 0.0;     // time of the last reading above the threshold
    double peakTime = 0.0;
    double peakMagnitude = 0.0;
    int readings = 0;         // number of above-threshold readings grouped here
    double peakLongitudinal = 0.0;  // forward acceleration at the peak (+ speeding up, - braking)
};

// Baseline calculations and real-recording analysis.
double SafeThreshold(const std::string testFile);
// resultName: if not empty, maneuvers are also written to results/<resultName>_maneuvers.csv.
void evaluateDrivingData(const std::string rawFile, double threshold,
                         const std::string& resultName = "",
                         double maxMergeGap = 1.0);
void evaluateGpsRecording(const std::string& label, const std::string& folder,
                          double threshold, double maxMergeGap = 1.0);
const char* maneuverDirection(const AggressiveManeuver& maneuver,
                              double minForwardShare = 0.5);
void labelManeuvers(std::vector<AggressiveManeuver>& maneuvers,
                    const std::vector<AccelXYZ>& accel,
                    const AxisCalibration& axis);
std::vector<AggressiveManeuver> groupExceedances(
    const std::vector<MagnitudeSample>& samples,
    double threshold,
    double maxMergeGap = 1.0,
    double maximumSampleGap = 0.2);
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
bool isRapidBrakeAccelSwitch(const MotionEvent& previous, const MotionEvent& next,
                             double maximumGapSeconds = 2.0);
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

// ---------------------------------------------------------------------------
// CSV readers (inheritance).
// CsvReader opens a file, skips the header and splits each row on commas.
// Each derived class only decides what its columns mean in parseRow().
// Rows that parseRow() rejects are counted as skipped.
class CsvReader {
public:
    virtual ~CsvReader() = default;
    bool read(const std::string& fileName);   // false if the file can't be opened
    int skippedRows() const { return skipped; }

protected:
    virtual void clear() = 0;                 // forget data from a previous read
    virtual bool parseRow(const std::vector<std::string>& fields) = 0;
    static bool parseNumber(const std::string& text, double& result);

private:
    int skipped = 0;
};

// phyphox Linear Accelerometer.csv: time, x, y, z.
class AccelerationReader : public CsvReader {
public:
    std::vector<AccelXYZ> samples;
protected:
    void clear() override { samples.clear(); }
    bool parseRow(const std::vector<std::string>& fields) override;
};

// phyphox Location.csv: column 0 = time, column 4 = speed (m/s), stored in km/h.
class GpsReader : public CsvReader {
public:
    std::vector<GpsSpeedReading> readings;
protected:
    void clear() override { readings.clear(); }
    bool parseRow(const std::vector<std::string>& fields) override;
};

// phyphox Raw Data.csv: column 0 = time, column 4 = absolute acceleration.
class MagnitudeReader : public CsvReader {
public:
    std::vector<MagnitudeSample> samples;
protected:
    void clear() override { samples.clear(); }
    bool parseRow(const std::vector<std::string>& fields) override;
};

// ---------------------------------------------------------------------------
// Tailgating analysis (composition): owns the two readers it needs and runs
// the same pipeline on every recording.
struct Scenario {
    std::string label;
    std::string folder;
    bool ready = false;
    AxisCalibration axis;
    int events = 0;
    int switches = 0;
    std::vector<SwitchWindow> windows;
    std::vector<MotionEvent> motionEvents;
};

class TailgatingAnalyzer {
public:
    // Analyses the traffic, simulated-tailgating and mixed recordings.
    void run();
    Scenario analyzeRecording(const std::string& label, const std::string& folder);
    void printScenario(const Scenario& scenario,
                       const TrafficSwitchReference& rule) const;
    void exportScenario(const Scenario& scenario,
                        const TrafficSwitchReference& rule) const;

private:
    AccelerationReader accelReader;
    GpsReader gpsReader;
};
