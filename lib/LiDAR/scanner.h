#ifndef SCANNER_H
#define SCANNER_H

#include "lidar.h"


struct ScannerConfig { //Default configuration for the scanner
    uint16_t minDistance = 30; //Ignore invalid 0 mm distance returns
    uint16_t maxDistance = 12000; //distance in mm (12000mm = 12m)
    uint8_t minIntensity = 25; //Ignore random stuff like dust, rain, etc. (0-255)
    float minLeftArc = 315.0f; //Minimum angle of the left arc to check for obstacles
    float maxLeftArc = 345.0f; //Maximum angle of the left arc to check for obstacles 
    float minRightArc = 15.0f; //Minimum angle of the right arc to check for obstacles 
    float maxRightArc = 45.0f; //Maximum angle of the right arc to check for obstacles 
    float centerArc = 15.0f; //Angle of the center arc to check for obstacles 
};

struct ArcScan {
    uint16_t leftMin = UINT16_MAX; //Checking for the minimum distance in the left arc of the scan
    uint16_t rightMin = UINT16_MAX; //Checking for the minimum distance in the right arc of the scan
    uint16_t centerMin = UINT16_MAX; //Checking for the minimum distance in the center arc of the scan

    bool leftvalid = false; //If the left arc has valid data
    bool rightvalid = false; //If the right arc has valid data
    bool centervalid = false; //If the center arc has valid data

    int16_t closerSide() const; //The side of the closest point in the scan 
    //(Left - Right) total distance, + = Left, - = Right

};

class Scanner {
public:
    void reset();
    void setConfigure(float minleftArc, float maxleftArc, float minrightArc, float maxrightArc, float centerArc);
    void update(const LiDARFrame &frame);
    bool available() const; 
    bool readScan(ArcScan &output);

private:
    ScannerConfig config_;
    uint16_t leftMin_ = UINT16_MAX;
    uint16_t rightMin_ = UINT16_MAX;
    uint16_t centerMin_ = UINT16_MAX;
    float Startdeg = 0.0f;
    float latchStartdeg = 60.0f;
    bool scanReady_ = false;
    bool prevAngleRead_ = false;
    ArcScan scan_ = {};

};

#endif
