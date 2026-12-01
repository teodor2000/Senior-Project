#include "DrivingAnalysis.h"
#include <iostream>

using namespace std;

int main() {
    double standard = SafeThreshold("test_motion_data.csv");
    if (standard < 0.0) return 1;

    cout << "Normal Threshold limit: " << standard << " m/s^2\n";
    evaluateDrivingData("raw_data2.csv", standard);
    cout << "\n=== ACCELERATION-ONLY TRAFFIC RECORDING ===\n";
    evaluateDrivingData("recordings/traffic_accel_only/Raw Data.csv", standard);

    // Recordings with GPS: each maneuver is labelled braking or acceleration.
    cout << "\n=== AGGRESSIVE MANEUVERS IN GPS RECORDINGS ===\n";
    evaluateGpsRecording("Original traffic reference", "traffic", standard);
    evaluateGpsRecording("Additional traffic reference", "traffic_extra", standard);
    evaluateGpsRecording("Simulated tailgating reference", "highway", standard);
    evaluateGpsRecording("Mixed, unannotated recording", "mixed", standard);
    inspectAccelerationAxes("raw_data2.csv");

    // The same analysis pipeline is applied to both references and the mixed trip.
    TailgatingAnalyzer tailgating;
    tailgating.run();
    return 0;
}