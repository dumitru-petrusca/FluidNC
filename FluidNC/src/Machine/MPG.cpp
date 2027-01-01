// Copyright (c) 2025 -  Dumitru Petrusca
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.
//
// MPG handling. Also see LimitPin::trigger and Protocol::protocol_do_limit for MPG mode handling

#include "MPG.h"

#include "../Motors/MotorDriver.h"
#include "Axes.h"
#include "Float.h"
#include <Arduino.h>
#include <driver/pcnt.h>
#include "../Pin.h"
#include "../Limit.h"     // limitsMinPosition/limitsMaxPosition
#include "../Stepping.h"  // Stepping::getSteps
#include <cmath>

constexpr float          F            = 1000;  // 1000 ms/sec
static auto              ALPHA        = Float::fromDouble(1.0 / 10.0);
static const auto        BETA         = 1 - ALPHA;
static constexpr auto    MAX_MPG_RATE = 2.0f;    // Hz
static constexpr int32_t MAX_PULSE_DT = 500000;  // us
static portMUX_TYPE      MUX          = portMUX_INITIALIZER_UNLOCKED;

namespace Machine {
    void encoderISR(void* arg);

    void MPG::group(Configuration::HandlerBase& handler) {
        handler.item("a_pin", _aPin);
        handler.item("b_pin", _bPin);
        handler.item("reverse", _reverseTmp);
        handler.item("gain", _gainTmp);
        handler.item("pulses_per_rev", _pulsesPerRev);
        _reverse = Float(_reverseTmp ? -1 : 1);
        _maxGain = Float::fromDouble(_gainTmp);
    }

    bool MPG::init(Axis* axis, const double isrRatePerSec) {
        _axis        = axis;
        _axisNum     = _axis->getAxisNum();
        _axisBitMask = bitnum_to_mask(_axisNum);
        _isrRate     = Float::fromDouble(isrRatePerSec / F);  // step/ms

        if (_pulsesPerRev <= 0) {
            log_error("MPG on " << Axes::axisName(_axisNum) << " disabled: pulses_per_rev must be > 0");
            return false;
        }

        // Compute the minimum time between MPG pulses
        const auto pps = 4 * _pulsesPerRev * MAX_MPG_RATE;  // pulses/sec
        _minPulseDt    = Float::fromDouble(1000000.0f / pps);           // us

        _pcntUnit = static_cast<pcnt_unit_t>(PCNT_UNIT_0 + _axis->getAxisNum());

        // Initialize Bresenham parameters
        _maxStepRate            = Float::fromDouble(_axis->maxStepRate() / F);                          // step/ms

        // Resonance bands from axes/<a>/resonance_bands_mm_per_min, converted to step/ms
        const double stepMsPerMmMin = _axis->_stepsPerMm / 60.0 / F;  // (mm/min) -> step/ms
        _bandCount                  = 0;
        for (const auto& band : _axis->_resonanceBands) {
            if (_bandCount == MAX_RESONANCE_BANDS) {
                log_warn("  MPG uses only the first " << MAX_RESONANCE_BANDS << " resonance bands");
                break;
            }
            _bandLo[_bandCount] = Float::fromDouble(band.lo * stepMsPerMmMin);
            _bandHi[_bandCount] = Float::fromDouble(band.hi * stepMsPerMmMin);
            log_info("  Resonance skip: " << band.lo << "-" << band.hi << " mm/min (" << (band.lo * stepMsPerMmMin * F) << "-"
                                          << (band.hi * stepMsPerMmMin * F) << " steps/s)");
            ++_bandCount;
        }
        const auto acceleration = Float::fromDouble(_axis->_acceleration * axis->_stepsPerMm / F / F);  // (mm/ms^2) * (step/mm) = step/ms^2
        // Q19.12 resolution is 1/4096: tiny values round to 0 and would divide by zero below or never move
        if (_isrRate <= 0 || _maxStepRate <= 0 || acceleration <= 0 || acceleration / _isrRate <= 0) {
            log_error("MPG on " << Axes::axisName(_axisNum) << " disabled: max rate or acceleration x steps/mm is too small (accel "
                                << (_axis->_acceleration * axis->_stepsPerMm / F / F) << " step/ms^2)");
            return false;
        }
        _oneOver2a              = 1 / (2 * acceleration);
        _stepRateIncrement      = acceleration / _isrRate;  // (step/ms^2) / (1/ms) = step/ms
        _currentStepRate        = 0;                        // motor starts at the bottom of the acceleration ramp
        _error                  = -_isrRate;
        _maxError               = 2 * _maxStepRate - _isrRate;  // max rate

        pcnt_config_t pcnt_config0 = {
            .pulse_gpio_num = _aPin.getNative(Pin::Capabilities::Input),  // rotary encoder A pin
            .ctrl_gpio_num  = _bPin.getNative(Pin::Capabilities::Input),  // rotary encoder B pin
            .lctrl_mode     = PCNT_MODE_KEEP,                             // B low
            .hctrl_mode     = PCNT_MODE_REVERSE,                          // B high
            .pos_mode       = PCNT_COUNT_INC,                             // A rising
            .neg_mode       = PCNT_COUNT_DEC,                             // A falling
            .counter_h_lim  = 30000,                                      // Set the counter upper limit to 30000
            .counter_l_lim  = -30000,                                     // Set the counter lower limit to -30000
            .unit           = _pcntUnit,                                  // Use PCNT unit
            .channel        = PCNT_CHANNEL_0,                             // Use PCNT channel 0
        };
        pcnt_unit_config(&pcnt_config0);

        pcnt_config_t pcnt_config1 = {
            .pulse_gpio_num = _bPin.getNative(Pin::Capabilities::Input),
            .ctrl_gpio_num  = _aPin.getNative(Pin::Capabilities::Input),
            .lctrl_mode     = PCNT_MODE_REVERSE,  // A low
            .hctrl_mode     = PCNT_MODE_KEEP,     // A high
            .pos_mode       = PCNT_COUNT_INC,     // B rising
            .neg_mode       = PCNT_COUNT_DEC,     // B falling
            .counter_h_lim  = 30000,
            .counter_l_lim  = -30000,
            .unit           = _pcntUnit,
            .channel        = PCNT_CHANNEL_1,
        };
        pcnt_unit_config(&pcnt_config1);
        pcnt_set_filter_value(_pcntUnit, 1000);                 // Set the filter value to 1000 * 12.5ns = 12.5us filter
        pcnt_filter_enable(_pcntUnit);                          // Enable the filter
        pcnt_event_enable(_pcntUnit, PCNT_EVT_THRES_0);         // Enable event for threshold 0
        pcnt_set_event_value(_pcntUnit, PCNT_EVT_THRES_0, 1);   // Trigger ISR on count +1
        pcnt_event_enable(_pcntUnit, PCNT_EVT_THRES_1);         // Enable event for threshold 1
        pcnt_set_event_value(_pcntUnit, PCNT_EVT_THRES_1, -1);  // Trigger ISR on count -1
        pcnt_counter_pause(_pcntUnit);                          // Pause the counter
        pcnt_counter_clear(_pcntUnit);                          // Clear the counter
        pcnt_isr_service_install(0);                            // Install the ISR service
        pcnt_isr_handler_add(_pcntUnit, encoderISR, this);      // Register the ISR handler
        pcnt_counter_resume(_pcntUnit);                         // Start the counter

        log_info(" MPG A:" << _aPin << " B:" << _bPin << " Gain: " << _maxGain.toDouble());
        log_info("  ISR rate (step/s)       :" << isrRatePerSec);
        log_info("  ISR rate (step/ms)      :" << _isrRate.toDouble());
        log_info("  Max Step Rate (step/ms) :" << _maxStepRate.toDouble());
        log_info("  Acceleration (step/ms^2):" << acceleration.toDouble());
        log_info("  1/2a                    :" << _oneOver2a.toDouble());
        log_info("  Rate Increment (step/ms):" << _stepRateIncrement.toDouble());
        log_info("  Acceleration Steps      :" << (_oneOver2a * _maxStepRate * _maxStepRate).toDouble());
        log_info("  Min Pulse Period (us)   :" << _minPulseDt.toDouble());
        return true;
    }

    void IRAM_ATTR encoderISR(void* arg) {
        auto* mpg = static_cast<MPG*>(arg);
        // get the count and clear the counter
        int16_t count;
        pcnt_get_counter_value(mpg->_pcntUnit, &count);
        pcnt_counter_clear(mpg->_pcntUnit);
        if (count == 0) {
            return;
        }
        // measure time since last pulse
        const auto time     = esp_timer_get_time();                                // us
        const auto dt       = min(time - mpg->_lastPulseTime, i64(MAX_PULSE_DT));  // us
        mpg->_lastPulseTime = time;
        // compute the average pulse interval in us
        mpg->_pulseDt = ALPHA * i32(dt / abs(count)) + BETA * mpg->_pulseDt;
        // compute the gain
        const auto x    = mpg->_minPulseDt / mpg->_pulseDt;
        const auto gain = min(1 + (mpg->_maxGain - 1) * x, mpg->_maxGain);
        // compute step count increment
        const auto totalStepIncrement = gain * count * mpg->_reverse;
        // quit if we're moving into a triggered limit, or while stopping
        if (mpg->_stopping || mpg->limitBlocks(totalStepIncrement)) {
            // The system will not enter the alarm state or limit the motors
            // See LimitPin::trigger and Protocol::protocol_do_limit for MPG mode handling
            return;
        }
        mpg->incrementStepCountClamped(totalStepIncrement);
    }

    Float IRAM_ATTR MPG::getStepDirection() const {
        if (_locked) {
            return 0;
        }
        // Snapshot _step_count atomically to avoid race conditions
        const auto currentStepCount = getStepCount();
        if (currentStepCount >= 1) {
            return 1;
        }
        if (currentStepCount <= -1) {
            return -1;
        }
        return 0;
    }

    int32_t IRAM_ATTR MPG::getStep() {
        // Snapshot the step count atomically to avoid race conditions
        const auto currentStepCount = getStepCount();
        const auto wanted           = getStepDirection();  // direction the wheel asks for (+1, -1, 0)

        // The wheel reversed while the axis is still moving: keep going the old
        // way while decelerating, and reverse only from standstill.  The extra
        // steps are added to the queue, so the axis comes back to the wheel's
        // position.  (Taking the direction straight from the count's sign made
        // a fast reversal an instant 2x-speed velocity jump.)
        const bool reversing = _motionDir != 0 && wanted != 0 && wanted != _motionDir && _currentStepRate > 0;

        // compute the number of steps required to ramp down from the current rate
        const auto rampDownStepCount = _oneOver2a * _currentStepRate * _currentStepRate;
        const bool accelerating      = !reversing && currentStepCount.abs() > rampDownStepCount;
        // accelerate or decelerate accordingly
        if (accelerating) {
            _currentStepRate += _stepRateIncrement;  // accelerate
            if (_currentStepRate > _maxStepRate) {
                _currentStepRate = _maxStepRate;
            }
        } else {
            _currentStepRate -= _stepRateIncrement;  // decelerate
            if (_currentStepRate < 0) {
                _currentStepRate = 0;
            }
        }

        // Resonance skip: never run inside a band, jump across it (to the top edge
        // while accelerating, the bottom edge while decelerating); a steady demand
        // inside a band alternates between its edges.  Bands are sorted and don't
        // touch, so an edge is never inside another band.  This only helps while
        // the axis moves continuously; at very slow wheel speeds the step pulses
        // simply follow the wheel counts.
        for (int i = 0; i < _bandCount; i++) {
            if (_currentStepRate > _bandLo[i] && _currentStepRate < _bandHi[i]) {
                _currentStepRate = accelerating ? _bandHi[i] : _bandLo[i];
                break;
            }
        }

        // Emit steps using Bresenham algorithm
        _error += _currentStepRate * 2;  // advance the Bresenham algorithm
        const Float direction = reversing ? Float(_motionDir) : wanted;
        if (direction != 0 && limitBlocks(direction)) {
            // A switch tripped while steps were still queued: drop them and stop here.
            portENTER_CRITICAL_ISR(&MUX);
            _stepCount = 0;
            portEXIT_CRITICAL_ISR(&MUX);
            _currentStepRate = 0;
            _motionDir       = 0;
            return 0;
        }
        if (direction != 0) {            // there is a step to make
            if (_error > 0) {            // are we allowed to make the step now?
                _error -= _isrRate * 2;  // deduct the "cost" of the step
                incrementStepCount(-direction);
                _motionDir = int8_t(direction.toInt());
                return direction.toInt();
            }
        } else if (_error > _maxError) {
            _error = _maxError;  // cap the error
        }
        if (_currentStepRate <= 0) {
            _motionDir = 0;  // stopped: the next move may start in either direction
        }
        return 0;
    }

    // True if moving in the direction of `dir` would push into an active limit
    // switch on any motor of this axis (both motors of a ganged axis are checked),
    // or one step past a soft limit.
    bool IRAM_ATTR MPG::limitBlocks(const Float dir) const {
        const MotorMask motors = Axes::axes_to_motors(_axisBitMask);
        if (dir > 0) {
            return (Axes::posLimitMask & motors) != 0 || (_softLimited && Stepping::getSteps(_axisNum) >= _maxSteps);
        }
        if (dir < 0) {
            return (Axes::negLimitMask & motors) != 0 || (_softLimited && Stepping::getSteps(_axisNum) <= _minSteps);
        }
        return false;
    }

    // Add wheel counts, keeping the final position (current + queued steps)
    // inside the soft limits so the ramp decelerates into the limit.
    // Integer math only: this runs in the PCNT ISR.
    void IRAM_ATTR MPG::incrementStepCountClamped(const Float inc) {
        portENTER_CRITICAL_ISR(&MUX);
        auto count = _stepCount + inc;
        if (_softLimited) {
            const int32_t pos  = Stepping::getSteps(_axisNum);
            const int32_t room = _maxSteps - pos;  // steps left in + direction
            const int32_t back = _minSteps - pos;  // steps left in - direction (<= 0)
            if (count > 0 && count.toInt() > room) {
                count = room > 0 ? Float::wrap(room << FRACTION_BITS) : Float::wrap(0);
            } else if (count < 0 && count.toInt() < back) {
                count = back < 0 ? Float::wrap(back << FRACTION_BITS) : Float::wrap(0);
            }
        }
        _stepCount = count;
        portEXIT_CRITICAL_ISR(&MUX);
    }

    void MPG::prepare() {
        portENTER_CRITICAL(&MUX);
        _stepCount       = 0;
        _currentStepRate = 0;
        _error           = -_isrRate;
        _stopping        = false;
        _motionDir       = 0;
        portEXIT_CRITICAL(&MUX);

        _softLimited = _axis->_softLimits;
        if (_softLimited) {
            _minSteps = int32_t(std::ceil(limitsMinPosition(_axisNum) * _axis->_stepsPerMm));
            _maxSteps = int32_t(std::floor(limitsMaxPosition(_axisNum) * _axis->_stepsPerMm));
        }
    }

    void MPG::requestStop() {
        _stopping = true;
        // Keep only the steps needed to ramp down from the current rate
        portENTER_CRITICAL(&MUX);
        const auto rampDown = _oneOver2a * _currentStepRate * _currentStepRate;
        if (_stepCount > rampDown) {
            _stepCount = rampDown;
        } else if (_stepCount < -rampDown) {
            _stepCount = -rampDown;
        }
        portEXIT_CRITICAL(&MUX);
    }

    bool MPG::isMoving() const {
        return getStepCount().abs() >= 1 || _currentStepRate > 0;
    }

    Float IRAM_ATTR MPG::getStepCount() const {
        portENTER_CRITICAL_ISR(&MUX);
        const auto currentStepCount = _stepCount;
        portEXIT_CRITICAL_ISR(&MUX);
        return currentStepCount;
    }

    void IRAM_ATTR MPG::incrementStepCount(const Float inc) {
        portENTER_CRITICAL_ISR(&MUX);
        _stepCount += inc;
        portEXIT_CRITICAL_ISR(&MUX);
    }

    void MPG::reset() {
        portENTER_CRITICAL_ISR(&MUX);
        _stepCount = 0;
        portEXIT_CRITICAL_ISR(&MUX);
    }

    void MPG::toggleLocked() {
        reset();
        _locked = !_locked;
    }
}
