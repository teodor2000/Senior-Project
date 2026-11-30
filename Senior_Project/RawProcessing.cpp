#include "DrivingAnalysis.h"
#include <iostream>

using namespace std;

int main() {
    double standard = SafeThreshold("test_motion_data.csv");
    if (standard < 0.0) return 1;  // Do not classify with a missing reference.

    cout << "Normal Threshold limit: "
         << standard << " m/s^2\n";

    evaluateDrivingData("raw_data2.csv", standard);
    cout << "\n=== ADDITIONAL ACCELERATION-ONLY TRAFFIC RECORDING ===\n";
    evaluateDrivingData("recordings/traffic_accel_only/Raw Data.csv", standard);
    inspectAccelerationAxes("raw_data2.csv");

    // Calibrated acceleration/braking analysis (GPS used for axis alignment).
    analyzeCalibratedAccelBraking(
        "recordings/traffic/Linear Accelerometer.csv",
        "recordings/traffic/Location.csv", "Traffic reference");
    analyzeCalibratedAccelBraking(
        "recordings/highway/Linear Accelerometer.csv",
        "recordings/highway/Location.csv", "Simulated tailgating");
    analyzeCalibratedAccelBraking(
        "recordings/mixed/Linear Accelerometer.csv",
        "recordings/mixed/Location.csv", "Mixed recording");
    analyzeCalibratedAccelBraking(
        "recordings/traffic_extra/Linear Accelerometer.csv",
        "recordings/traffic_extra/Location.csv", "Additional traffic recording");

    analyzeGpsContext("recordings/traffic/Location.csv");

    analyzeGpsContext("recordings/highway/Location.csv");

    analyzeGpsContext("recordings/mixed/Location.csv");
    analyzeGpsContext("recordings/traffic_extra/Location.csv");


    return 0;
}
