// Copyright (c) 2021 -  Stefan de Bruijn
// Copyright (c) 2021 -  Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Configuration/Configurable.h"
// #include "Axes.h"
#include "Motor.h"
#include "Homing.h"
#include "MPG.h"

#include <string>
#include <vector>

namespace MotorDrivers {
    class MotorDriver;
}

namespace Machine {
    class MPG;

    class Axis : public Configuration::Configurable {
        axis_t  _axis;
        motor_t motorsWithSwitches();

    public:
        Axis(axis_t currentAxis) : _axis(currentAxis) {
            for (motor_t motor = 0; motor < MAX_MOTORS_PER_AXIS; ++motor) {
                _motors[motor] = nullptr;
            }
        }

        static const int MAX_MOTORS_PER_AXIS = 2;

        Motor*  _motors[MAX_MOTORS_PER_AXIS];
        Homing* _homing = nullptr;
        MPG*    _mpg    = nullptr;

        float _stepsPerMm   = 80.0f;
        float _maxRate      = 1000.0f;
        float _acceleration = 25.0f;
        float _maxTravel    = 1000.0f;
        bool  _softLimits   = false;
        bool  _idleDisable  = true;

        // Feed bands where this axis resonates (mm/min), parsed from
        // resonance_bands_mm_per_min (mm/min); sorted by lo, non-overlapping, non-touching.
        struct ResonanceBand {
            float lo;
            float hi;
        };
        std::string                _resonanceBandsMmPerMin;
        std::vector<ResonanceBand> _resonanceBands;

        // Configuration system helpers:
        void group(Configuration::HandlerBase& handler) override;
        void afterParse() override;

        // Checks if a motor matches this axis:
        bool hasMotor(const MotorDrivers::MotorDriver* const driver) const;
        bool hasDualMotor();

        float commonPulloff();
        float extraPulloff();

        void     init(uint32_t isrRate);
        [[nodiscard]] double maxStepRate() const;
        void     config_motors();
        bool     can_home();

        axis_t getAxisNum();

        ~Axis();

    private:
        void parseResonanceBands();
    };
}
