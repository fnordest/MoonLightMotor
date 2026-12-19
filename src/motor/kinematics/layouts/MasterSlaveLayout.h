#pragma once

#include "motor/kinematics/layouts/KinematicsLayoutBase.h"

#include <cmath>
#include <cstdlib>
#include <cerrno>

namespace mm {

/// Defines the signed affine relationship between master and slave positions.
/// The controller validates the ratio and offset before using either transform.
class MasterSlaveLayout : public KinematicsLayoutBase {
public:

    void defineControls() override {
        KinematicsLayoutBase::defineControls();

        controls_.addText("ratio", ratioText_, sizeof(ratioText_));

        controls_.addText("offsetMm", offsetText_, sizeof(offsetText_));
    }

    bool valid() const override {
        double ratio = 0.0;
        double offset = 0.0;

        return parseNumber(ratioText_, ratio) &&
            parseNumber(offsetText_, offset) &&
            ratio != 0.0;
    }

    double ratio() const {
        double value = 0.0;

        parseNumber(ratioText_, value);

        return value;
    }

    double offsetMm() const {
        double value = 0.0;

        parseNumber(offsetText_, value);

        return value;
    }

    double slavePositionMm(double masterPositionMm) const
    {
        return masterPositionMm * ratio() +
            offsetMm();
    }

    double masterPositionMm(double slavePositionMm) const
    {
        return (slavePositionMm - offsetMm()) /
            ratio();
    }

private:

    char ratioText_[24] = "1.0";

    char offsetText_[24] = "0.0";

    static bool parseNumber(const char* text, double& value)
    {
        if (!text || !*text)
            return false;

        errno = 0;

        char* end = nullptr;

        const double parsed =
            std::strtod(text, &end);

        if (errno == ERANGE || end == text || *end != '\0' || !std::isfinite(parsed))
        {
            return false;
        }

        value = parsed;

        return true;
    }
};

} // namespace mm
