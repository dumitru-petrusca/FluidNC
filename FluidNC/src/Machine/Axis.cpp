#include "Axes.h"
#include "Axis.h"
#include "MachineConfig.h"  // config

#include <cstring>
#include <cstdlib>
#include <algorithm>

namespace Machine {
    void Axis::group(Configuration::HandlerBase& handler) {
        // @config steps_per_mm
        // @default 80.0
        // @tuning per-machine
        // Controller-side step-pulse resolution for this axis -- really "steps per GCode
        // unit," despite the name: in G21 (mm) mode, a one-unit move issues this many step
        // pulses; for a linear (XYZ) axis in G20 (inches) mode, the step count is instead
        // multiplied by 25.4. A rotary (ABC) axis always issues this many pulses per unit,
        // regardless of G20/G21. If using a microstepping driver, this already needs to
        // include the microstep multiplier.
        handler.item("steps_per_mm", _stepsPerMm, 0.001, 100000.0);

        // @config max_rate_mm_per_min
        // @default 1000.0
        // @tuning per-machine
        // Maximum feed rate (rapids and feed moves alike are capped here) for this axis.
        handler.item("max_rate_mm_per_min", _maxRate, 0.001, 250000.0);

        // @config acceleration_mm_per_sec2
        // @default 25.0
        // @tuning per-machine
        // Acceleration used for this axis's motion ramps.
        handler.item("acceleration_mm_per_sec2", _acceleration, 0.001, 100000.0);

        // @config max_travel_mm
        // @default 1000.0
        // @tuning per-machine
        // Working length of the axis, measured from its position immediately after homing
        // pull-off. If a second limit switch exists at the far end of travel (for hard
        // limits), make sure this value stays short enough that a soft-limit alarm trips
        // before that second switch would be physically reached.
        handler.item("max_travel_mm", _maxTravel, 0.1, 10000000.0);

        // @config soft_limits
        // @default false
        // @tuning typical
        // When true, a move that would exceed max_travel_mm is aborted before it starts;
        // jogs are instead constrained to stop at the travel limit rather than alarming.
        // Relies on accurate machine position, so the axis should be homed first -- always
        // home before jogging or running GCode when soft limits are enabled.
        handler.item("soft_limits", _softLimits);

        // @config idle_disable
        // @default true
        // Whether this axis participates in stepping.idle_ms auto-disable. Set to false to
        // keep this axis's motor(s) always enabled regardless of the global idle timeout --
        // e.g. a Z axis that would otherwise fall, or an RC servo axis that needs to stay
        // enabled to hold position.
        handler.item("idle_disable", _idleDisable);

        // @config resonance_bands_mm_per_min
        // @default (none)
        // @tuning per-machine
        // Feed-rate bands (mm/min) where this axis resonates, as mean+-range (or mean±range)
        // separated by spaces or commas, e.g. "16.85+-1 190+-10" (lo-hi such as "15.85-17.85" also
        // works). Handwheel (MPG) motion never cruises inside a band; it jumps across.
        // Resonance follows motor speed, so the bands stay valid when the driver
        // microstepping (and steps_per_mm) changes.
        handler.item("resonance_bands_mm_per_min", _resonanceBandsMmPerMin);

        handler.section("homing", _homing);
        handler.section("mpg", _mpg);

        char tmp[7];
        tmp[0] = 0;
        strcat(tmp, "motor");

        for (size_t i = 0; i < MAX_MOTORS_PER_AXIS; ++i) {
            tmp[5] = char(i + '0');
            tmp[6] = '\0';
            handler.section(tmp, _motors[i], _axis, i);
        }
    }

    void Axis::afterParse() {
        if (_motors[0] == nullptr) {
            _motors[0] = new Machine::Motor(_axis, 0);
        }
        parseResonanceBands();
    }

    // "16.85+-1 190+-10" (or "lo-hi"; spaces and/or commas) -> sorted, merged bands
    void Axis::parseResonanceBands() {
        _resonanceBands.clear();
        const std::string& s = _resonanceBandsMmPerMin;
        auto isSep = [](char c) { return c == ' ' || c == ',' || c == '\t'; };
        size_t i = 0;
        while (i < s.size()) {
            while (i < s.size() && isSep(s[i])) {
                ++i;
            }
            size_t start = i;
            while (i < s.size() && !isSep(s[i])) {
                ++i;
            }
            if (start == i) {
                break;
            }
            const std::string token = s.substr(start, i - start);
            const char*       str   = token.c_str();
            char*             end   = nullptr;
            const float       first = std::strtof(str, &end);
            float             lo = 0, hi = 0;
            bool              ok = false;
            const bool        plusMinus = end != str && ((end[0] == '+' && end[1] == '-') ||                     // +-
                                                  (uint8_t(end[0]) == 0xC2 && uint8_t(end[1]) == 0xB1));  // ± (UTF-8)
            if (plusMinus) {  // center+-range
                const char* rStr  = end + 2;
                const float range = std::strtof(rStr, &end);
                lo                = first - range;
                hi                = first + range;
                ok                = end != rStr && *end == '\0' && range > 0 && lo > 0;
            } else if (end != str && *end == '-') {  // lo-hi
                const char* hiStr = end + 1;
                lo                = first;
                hi                = std::strtof(hiStr, &end);
                ok                = end != hiStr && *end == '\0' && lo > 0 && hi > lo;
            }
            if (!ok) {
                log_config_error("Axis " << Axes::axisName(_axis) << " resonance_bands_mm_per_min: bad band '" << token
                                         << "' (use mean+-range in mm/min, e.g. 16.85+-1)");
                continue;
            }
            _resonanceBands.push_back({ lo, hi });
        }
        std::sort(_resonanceBands.begin(), _resonanceBands.end(), [](const ResonanceBand& a, const ResonanceBand& b) {
            return a.lo < b.lo;
        });
        // Merge overlapping or touching bands so a band edge is never inside another band
        std::vector<ResonanceBand> merged;
        for (const auto& band : _resonanceBands) {
            if (!merged.empty() && band.lo <= merged.back().hi) {
                merged.back().hi = std::max(merged.back().hi, band.hi);
            } else {
                merged.push_back(band);
            }
        }
        _resonanceBands = std::move(merged);
    }

    double Axis::maxStepRate() const {
        return _stepsPerMm * _maxRate / 60.0;
    }

    void Axis::init(uint32_t isrRate) {
        auto stepRate = maxStepRate();
        auto     maxRate  = Stepping::maxPulsesPerSec();
        if (stepRate > maxRate) {
            log_config_error("Axis " << Axes::axisName(_axis) << " stepping rate " << stepRate
                                     << " steps/sec exceeds the maximum rate " << maxRate);
        }

        for (size_t i = 0; i < Axis::MAX_MOTORS_PER_AXIS; i++) {
            auto m = _motors[i];
            if (m) {
                log_info("  Motor" << i);
                m->init();
            }
        }
        if (_homing && _homing->_cycle >= 0) {
            _homing->init();
            set_bitnum(Axes::homingMask, _axis);
        }

        if (!_motors[0] && _motors[1]) {
            log_config_error("motor1 defined without motor0");
        }

        // If dual motors and only one motor has switches, this is the configuration
        // for a POG style squaring. The switch should report as being on both axes
        if (hasDualMotor() && (motorsWithSwitches() == 1)) {
            _motors[0]->makeDualSwitches();
            _motors[1]->makeDualSwitches();
        }

        // see if the configured switches support the homing direction.
        if (_homing) {
            bool homing_dir_supported = false;
            auto direction            = _homing->_positiveDirection;
            for (motor_t i = 0; i < MAX_MOTORS_PER_AXIS; i++) {
                auto m = _motors[i];
                if (m && m->supports_homing_dir(direction)) {
                    homing_dir_supported = true;
                    break;
                }
            }
            if (!homing_dir_supported) {
                log_warn("  Limit switches do not support " << (direction ? "positive" : "negative") << " homing dir");
            }
        }

        if (_mpg && !_mpg->init(this, isrRate)) {
            delete _mpg;
            _mpg = nullptr;
        }
    }

    void Axis::config_motors() {
        for (motor_t motor = 0; motor < Axis::MAX_MOTORS_PER_AXIS; ++motor) {
            auto mot = _motors[motor];
            if (mot)
                mot->config_motor();
        }
    }

    // Checks if a motor matches this axis:
    bool Axis::hasMotor(const MotorDrivers::MotorDriver* const driver) const {
        for (size_t i = 0; i < MAX_MOTORS_PER_AXIS; i++) {
            auto m = _motors[i];
            if (m && m->_driver == driver) {
                return true;
            }
        }
        return false;
    }

    // Does this axis have 2 motors?
    bool Axis::hasDualMotor() {
        return _motors[0] && _motors[0]->isReal() && _motors[1] && _motors[1]->isReal();
    }

    // How many motors have switches defined?
    motor_t Axis::motorsWithSwitches() {
        motor_t count = 0;
        for (motor_t i = 0; i < MAX_MOTORS_PER_AXIS; i++) {
            auto m = _motors[i];
            if (m && m->hasSwitches()) {
                count++;
            }
        }
        return count;
    }

    float Axis::commonPulloff() {
        auto motor0Pulloff = _motors[0]->_pulloff;
        if (hasDualMotor()) {
            auto motor1Pulloff = _motors[1]->_pulloff;
            return std::min(motor0Pulloff, motor1Pulloff);
        } else {
            return motor0Pulloff;
        }
    }

    // returns the offset between the pulloffs
    // value is positive when motor1 has a larger pulloff
    float Axis::extraPulloff() {
        if (hasDualMotor()) {
            return _motors[1]->_pulloff - _motors[0]->_pulloff;
        } else {
            return 0.0f;
        }
    }

    bool Axis::can_home() {
        for (motor_t i = 0; i < MAX_MOTORS_PER_AXIS; i++) {
            if (_motors[i]) {
                if (_motors[i]->can_home()) {
                    return true;
                }
            }
        }
        return false;
    }

    axis_t IRAM_ATTR Axis::getAxisNum() {
        return _axis;
    }

    Axis::~Axis() {
        for (size_t i = 0; i < MAX_MOTORS_PER_AXIS; i++) {
            if (_motors[i]) {
                delete _motors[i];
            }
        }
    }
}
