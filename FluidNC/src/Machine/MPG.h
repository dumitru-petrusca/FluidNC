// Copyright (c) 2025 -  Dumitru Petrusca
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "../Configuration/Configurable.h"
#include "Axis.h"
#include "Float.h"
#include <driver/pcnt.h>

namespace Machine {
    class Axis;

    class MPG : public Configuration::Configurable {
    public:
        MPG() = default;
        bool                init(Axis* axis, double isrRatePerSec);  // false: config can't work, MPG not started
        void                incrementStepCount(Float inc);
        void                toggleLocked();
        int32_t             getStep();
        [[nodiscard]] Float getStepCount() const;
        [[nodiscard]] bool  limitBlocks(Float dir) const;
        void                reset();

        Axis*    _axis;
        axis_t   _axisNum     = X_AXIS;
        uint32_t _axisBitMask = 0;

        Pin   _aPin;
        Pin   _bPin;
        float _pulsesPerRev = 500;
        bool  _reverseTmp   = false;
        Float _reverse      = 1;
        float _gainTmp      = 1;

        // MPG state
        bool        _locked        = false;
        pcnt_unit_t _pcntUnit      = PCNT_UNIT_0;
        Float       _maxGain       = 1;
        int64_t     _lastPulseTime = 0;
        Float       _pulseDt       = 1;
        Float       _minPulseDt    = 1;

        // Bresenham state
        Float _stepCount         = 0;
        Float _isrRate           = 1;
        Float _maxStepRate       = 1;
        Float _currentStepRate   = 1;
        Float _stepRateIncrement = 0;
        Float _oneOver2a         = 0;
        Float _error             = 0;
        Float _maxError          = 0;
        int8_t _motionDir        = 0;  // direction of the last step while moving (+1/-1), 0 when stopped

        // Resonance bands to skip, in step/ms (from the axis's resonance_bands_hz)
        static constexpr int MAX_RESONANCE_BANDS = 8;
        int                  _bandCount          = 0;
        Float                _bandLo[MAX_RESONANCE_BANDS];
        Float                _bandHi[MAX_RESONANCE_BANDS];

        // Soft limits, in axis steps (valid while MPG mode is on)
        bool    _softLimited = false;
        int32_t _minSteps    = 0;
        int32_t _maxSteps    = 0;

        // Set by requestStop(): ignore the wheel and ramp down to a stop
        volatile bool _stopping = false;

        void               prepare();      // reset motion state before MPG mode starts
        void               requestStop();  // decelerate to a stop, ignoring further wheel input
        [[nodiscard]] bool isMoving() const;
        void               incrementStepCountClamped(Float inc);  // PCNT ISR only

    private:
        [[nodiscard]] Float getStepDirection() const;

        // Configuration system helpers
        void group(Configuration::HandlerBase& handler) override;
        void afterParse() override {}
    };

}
