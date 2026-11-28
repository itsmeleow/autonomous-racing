#include "scanner.h"
#include <Arduino.h>

int16_t ArcScan::closerSide() const {
    if (!leftvalid || !rightvalid) {
        return 0; // No valid data
    } else {
        return static_cast<int16_t>(leftMin) - static_cast<int16_t>(rightMin);
    }
}

void Scanner::reset() {
    leftMin_ = UINT16_MAX;
    rightMin_ = UINT16_MAX;
    centerMin_ = UINT16_MAX;
    prevAngleRead_ = false;
    scanReady_ = false;
    Startdeg = 0.0f;
    scan_ = {}; 
}

void Scanner::update(const LiDARFrame &frame) {
    // Process the LiDAR frame to update the scanner's state
    // This function would typically analyze the frame data and update leftMin_, rightMin_, centerMin_, etc.
    // For example, it could iterate through the points in the frame and check their distances and angles
    // against the configured arcs to determine if they are valid and update the minimum distances accordingly.

    const float startAngle = frame.start_angle / 100.0f; // Convert to degrees
    const float endAngle = frame.end_angle / 100.0f; // Convert to degrees

    if (prevAngleRead_ && Startdeg < latchdeg && startAngle >= latchdeg && (startAngle - Startdeg) < 90.0f) {
        scan_.leftMin = leftMin_;
        scan_.rightMin = rightMin_;
        scan_.centerMin = centerMin_;
        scan_.leftvalid = (leftMin_ != UINT16_MAX);
        scan_.rightvalid = (rightMin_ != UINT16_MAX);
        scan_.centervalid = (centerMin_ != UINT16_MAX);
        scanReady_ = true; 

        leftMin_   = UINT16_MAX;
        rightMin_  = UINT16_MAX;
        centerMin_ = UINT16_MAX;
    }

    Startdeg = startAngle;
    prevAngleRead_ = true;

    float diffAngle = endAngle - startAngle;
    if (diffAngle < 0.0f) {
        diffAngle += 360.0f;
    }

    const float stepAngle = diffAngle / static_cast<float>(POINT_PER_PACK - 1);

    for (size_t i = 0; i < POINT_PER_PACK; ++i) {
        const uint16_t distance = frame.point[i].distance;
        const uint8_t intensity = frame.point[i].intensity;

        if (distance < config_.minDistance || distance > config_.maxDistance || intensity < config_.minIntensity) {
            continue; // Ignore invalid points
        }
        float angle = startAngle + stepAngle * i; 
        if (angle >= 360.0f) {
            angle -= 360.0f;
        }

        if (angle >= config_.minLeftArc && angle <= config_.maxLeftArc) {
            if (distance < leftMin_) {
                leftMin_ = distance;
            }
        } else if (angle >= config_.minRightArc && angle <= config_.maxRightArc) {
            if (distance < rightMin_) {
                rightMin_ = distance;
            }
        } else if (angle >= 360.0f - config_.centerArc || angle <= config_.centerArc ) {
            if (distance < centerMin_) {
                centerMin_ = distance;
            }
        }

    }

}

bool Scanner::available() const {
    return scanReady_;
}

bool Scanner::readScan(ArcScan &output) {
    if (!scanReady_) {
        return false;
    }
    output = scan_;
    scanReady_ = false; // Reset the ready flag after reading
    return true;
}

void Scanner::Printstuff(const ArcScan &scan) const {
    Serial.print("Left Min: ");
    Serial.print(scan.leftMin);
    Serial.print(" | Right Min: ");
    Serial.print(scan.rightMin);
    Serial.print(" | Center Min: ");
    Serial.print(scan.centerMin);
    Serial.print(" | Left Valid: ");
    Serial.print(scan.leftvalid);
    Serial.print(" | Right Valid: ");
    Serial.print(scan.rightvalid);
    Serial.print(" | Center Valid: ");
    Serial.println(scan.centervalid);
}


