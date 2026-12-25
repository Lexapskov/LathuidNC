#include "Module.h"
#include "Pin.h"
#include "System.h"
#include "Stepper.h"
#include "Planner.h"
#include "MotionControl.h"
#include "Protocol.h"
#include "Report.h"
#include "Settings.h"
#include "Machine/MachineConfig.h"
#include <cmath>

#if defined(ESP32)
#include <Preferences.h>
#include "driver/pulse_cnt.h"
#endif

namespace {

class DroScales;
}
static DroScales* s_dro = nullptr;
namespace {

class DroScales : public ConfigurableModule, public Module {
private:
    Pin _xAPin;
    Pin _xBPin;
    float _xRes = 0.005f;
    bool _xInvert = false;

    Pin _zAPin;
    Pin _zBPin;
    float _zRes = 0.005f;
    bool _zInvert = false;

    float _followingErrMm = 0.25f;
    float _backlashX = 0.0f;
    float _backlashZ = 0.0f;

    int32_t _lastSyncedStepsX = 0;
    int32_t _lastSyncedStepsZ = 0;
    uint32_t _lastPollMs = 0;
    uint32_t _idleSettleStartMs = 0;
    bool _wasMoving = false;
    float _startMposX = 0.0f;
    float _startMposZ = 0.0f;
    float _startScaleX = 0.0f;
    float _startScaleZ = 0.0f;
    bool _calibrating = false; // <-- Исправлено: объявление флага вместо if
    int64_t _accTicksX = 0;
    int64_t _accTicksZ = 0;


#if defined(ESP32)
    pcnt_unit_handle_t _pcntX = nullptr;
    pcnt_unit_handle_t _pcntZ = nullptr;
    int _prevCountX = 0;
    int _prevCountZ = 0;

    bool setupPcntUnit(Pin& pinA, Pin& pinB, pcnt_unit_handle_t& unit) {
        if (pinA.undefined() || pinB.undefined()) {
            return false;
        }
        int gpioA = pinA.getNative(Pin::Capabilities::Input);
        int gpioB = pinB.getNative(Pin::Capabilities::Input);

        pcnt_unit_config_t unit_cfg = {};
        unit_cfg.low_limit = -30000;
        unit_cfg.high_limit = 30000;
        if (pcnt_new_unit(&unit_cfg, &unit) != ESP_OK) {
            return false;
        }

        pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 1500 };
        pcnt_unit_set_glitch_filter(unit, &filter_cfg);

        pcnt_chan_config_t chan_a_cfg = {};
        chan_a_cfg.edge_gpio_num = gpioA;
        chan_a_cfg.level_gpio_num = gpioB;
        pcnt_channel_handle_t chan_a = nullptr;
        pcnt_new_channel(unit, &chan_a_cfg, &chan_a);

        pcnt_chan_config_t chan_b_cfg = {};
        chan_b_cfg.edge_gpio_num = gpioB;
        chan_b_cfg.level_gpio_num = gpioA;
        pcnt_channel_handle_t chan_b = nullptr;
        pcnt_new_channel(unit, &chan_b_cfg, &chan_b);

        pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
        pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
        pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
        pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

        pcnt_unit_enable(unit);
        pcnt_unit_clear_count(unit);
        pcnt_unit_start(unit);
        return true;
    }
#endif
    void readCounters() {
#if defined(ESP32)
        if (_pcntX) {
            int count = 0;
            pcnt_unit_get_count(_pcntX, &count);
            int delta = count - _prevCountX;
            _prevCountX = count;
            if (std::abs(count) > 20000) {
                pcnt_unit_clear_count(_pcntX);
                _prevCountX = 0;
            }
            _accTicksX += _xInvert ? -delta : delta;
        }
        if (_pcntZ) {
            int count = 0;
            pcnt_unit_get_count(_pcntZ, &count);
            int delta = count - _prevCountZ;
            _prevCountZ = count;
            if (std::abs(count) > 20000) {
                pcnt_unit_clear_count(_pcntZ);
                _prevCountZ = 0;
            }
            _accTicksZ += _zInvert ? -delta : delta;
        }
#endif
    }

    float getScaleMmX() const { return _accTicksX * _xRes; }
    float getScaleMmZ() const { return _accTicksZ * _zRes; }

    void loadBacklashNvs() {
#if defined(ESP32)
        Preferences prefs;
        if (prefs.begin("dro_scales", true)) {
            _backlashX = prefs.getFloat("bl_x", 0.0f);
            _backlashZ = prefs.getFloat("bl_z", 0.0f);
            prefs.end();
        }
#endif
    }

    void saveBacklashNvs() {
#if defined(ESP32)
        Preferences prefs;
        if (prefs.begin("dro_scales", false)) {
            prefs.putFloat("bl_x", _backlashX);
            prefs.putFloat("bl_z", _backlashZ);
            prefs.end();
        }
#endif
    }

    void syncMachineToScales() {
        if (!config->_axes) return;
        steps_t cur_steps[MAX_N_AXIS];
        get_steps(cur_steps);
        float pos[MAX_N_AXIS];
        steps_to_mpos(pos, cur_steps);
#if defined(ESP32)
        if (_pcntX) pos[X_AXIS] = getScaleMmX();
        if (_pcntZ && Axes::_numberAxis > Z_AXIS) pos[Z_AXIS] = getScaleMmZ();
#endif
        steps_t sx = motor_pos_to_steps(pos[X_AXIS], X_AXIS);
        steps_t sz = (Axes::_numberAxis > Z_AXIS) ? motor_pos_to_steps(pos[Z_AXIS], Z_AXIS) : 0;
        if (sx != _lastSyncedStepsX || sz != _lastSyncedStepsZ) {
            set_steps(X_AXIS, sx);
            if (Axes::_numberAxis > Z_AXIS) {
                set_steps(Z_AXIS, sz);
            }
            plan_sync_position();
            gc_sync_position();
            _lastSyncedStepsX = sx;
            _lastSyncedStepsZ = sz;
        }
    }

public:
    DroScales(const char* name) : ConfigurableModule(name), Module(name) { s_dro = this; }

    void group(Configuration::HandlerBase& handler) override {
        handler.item("x_a_pin", _xAPin);
        handler.item("x_b_pin", _xBPin);
        handler.item("x_resolution", _xRes, 0.0001f, 0.1f);
        handler.item("x_invert", _xInvert);
        handler.item("z_a_pin", _zAPin);
        handler.item("z_b_pin", _zBPin);
        handler.item("z_resolution", _zRes, 0.0001f, 0.1f);
        handler.item("z_invert", _zInvert);
        handler.item("following_error_mm", _followingErrMm, 0.01f, 5.0f);
    }

    void init() override {
        loadBacklashNvs();
#if defined(ESP32)
        bool okX = setupPcntUnit(_xAPin, _xBPin, _pcntX);
        bool okZ = setupPcntUnit(_zAPin, _zBPin, _pcntZ);
        if (okX || okZ) {
            log_info("DRO Scales initialized (X:" << (okX ? "OK" : "OFF") << " Z:" << (okZ ? "OK" : "OFF")
                     << " BL_X:" << _backlashX << " BL_Z:" << _backlashZ << ")");
        }
#endif
    }
    void poll() override {
#if defined(ESP32)
        if (!_pcntX && !_pcntZ) return;
        if (_calibrating) return; // <-- Перенесено сюда: блокируем фоновую синхронизацию и HardStop на время автотеста

        uint32_t now = millis();
        if (now - _lastPollMs < 40) return;
        _lastPollMs = now;

        readCounters();

        if (state_is(State::Cycle) || state_is(State::Jog)) {
            float* cur_mpos = get_mpos();
            if (!_wasMoving) {
                _wasMoving = true;
                _idleSettleStartMs = 0;
                _startMposX = cur_mpos[X_AXIS];
                _startScaleX = getScaleMmX();
                if (Axes::_numberAxis > Z_AXIS) {
                    _startMposZ = cur_mpos[Z_AXIS];
                    _startScaleZ = getScaleMmZ();
                }
            } else {
                if (_pcntX) {
                    float dMotorX = cur_mpos[X_AXIS] - _startMposX;
                    float dScaleX = getScaleMmX() - _startScaleX;
                    if (std::fabs(dMotorX - dScaleX) > (_followingErrMm + _backlashX)) {
                        send_alarm(ExecAlarm::HardStop);
                    }
                }
                if (_pcntZ && Axes::_numberAxis > Z_AXIS) {
                    float dMotorZ = cur_mpos[Z_AXIS] - _startMposZ;
                    float dScaleZ = getScaleMmZ() - _startScaleZ;
                    if (std::fabs(dMotorZ - dScaleZ) > (_followingErrMm + _backlashZ)) {
                        send_alarm(ExecAlarm::HardStop);
                    }
                }
            }
        } else if (state_is(State::Idle)) {
            if (_wasMoving) {
                if (_idleSettleStartMs == 0) {
                    _idleSettleStartMs = now;
                } else if (now - _idleSettleStartMs >= 150) {
                    _wasMoving = false;
                    syncMachineToScales();
                }
            } else {
                syncMachineToScales();
            }
        }
#endif
    }

    void status_report(Channel& out) override {
#if defined(ESP32)
        if (_pcntX || _pcntZ) {
            out << "|DRO:" << String(getScaleMmX(), 3).c_str() << "," << String(getScaleMmZ(), 3).c_str();
        }
#endif
    }

    void status_report_stream(LogStream& out) {
#if defined(ESP32)
        if (_pcntX || _pcntZ) {
            out << "|DRO:" << String(getScaleMmX(), 3).c_str() << "," << String(getScaleMmZ(), 3).c_str();
        }
#endif
    }

    Error calibrateBacklash(const char* value, AuthenticationLevel auth_level, Channel& out) {
#if defined(ESP32)
        if (!state_is(State::Idle)) {
            log_error("Machine must be Idle for backlash calibration");
            return Error::IdleError;
        }
        _calibrating = true;

        auto moveAndWait = [&](char axisChar, float distMm) {
            char cmd[64];
            snprintf(cmd, sizeof(cmd), "G91 G1 %c%.3f F180", axisChar, distMm);
            execute_line(cmd, out, auth_level, false);
            uint32_t t0 = millis();
            while (!state_is(State::Idle) && (millis() - t0 < 5000)) {
                protocol_execute_realtime();
                delay(10);
            }
            delay(250);
            readCounters();
        };

        auto runAxisTest = [&](char axisChar, float& outBacklash, bool hasScale, auto getScaleFn) {
            if (!hasScale) return;
            // Предварительный ход +1.0 мм для выборки начального зазора
            moveAndWait(axisChar, 1.0f);

            float sumBl = 0.0f;
            int validSamples = 0;
            const float stroke = 2.0f;

            for (int i = 0; i < 3; i++) {
                float p0 = getScaleFn();
                moveAndWait(axisChar, -stroke);
                float p1 = getScaleFn();
                float blNeg = stroke - std::fabs(p1 - p0);
                if (blNeg >= 0.0f && blNeg < 1.5f) {
                    sumBl += blNeg;
                    validSamples++;
                }

                moveAndWait(axisChar, stroke);
                float p2 = getScaleFn();
                float blPos = stroke - std::fabs(p2 - p1);
                if (blPos >= 0.0f && blPos < 1.5f) {
                    sumBl += blPos;
                    validSamples++;
                }
            }

            // Возврат в исходную точку (-1.0 мм)
            moveAndWait(axisChar, -1.0f);
            execute_line("G90", out, auth_level, false);

            outBacklash = (validSamples > 0) ? (sumBl / validSamples) : 0.0f;
        };

        runAxisTest('Z', _backlashZ, _pcntZ != nullptr, [&]() { return getScaleMmZ(); });
        runAxisTest('X', _backlashX, _pcntX != nullptr, [&]() { return getScaleMmX(); });

        _calibrating = false;
        saveBacklashNvs();
        syncMachineToScales();

        log_info_to(out, "Backlash (3x avg) -> X: " << String(_backlashX, 3).c_str()
                         << " mm, Z: " << String(_backlashZ, 3).c_str() << " mm");
#endif
        return Error::Ok;
    }

    Error reportDroStatus(const char* value, AuthenticationLevel auth_level, Channel& out) {
#if defined(ESP32)
        readCounters();
        log_info_to(out, "DRO X=" << String(getScaleMmX(), 3).c_str() << "mm (BL=" << String(_backlashX, 3).c_str()
                         << ") Z=" << String(getScaleMmZ(), 3).c_str() << "mm (BL=" << String(_backlashZ, 3).c_str() << ")");
#endif
        return Error::Ok;
    }};

class DroPoller : public Module {
public:
    DroPoller(const char* name) : Module(name) {}
    void poll() override {
        if (s_dro) s_dro->poll();
    }
    void status_report(Channel& out) override {
        if (s_dro) s_dro->status_report(out);
    }
};

ConfigurableModuleFactory::InstanceBuilder<DroScales> dro_module __attribute__((init_priority(110))) ("dro_scales");
ModuleFactory::InstanceBuilder<DroPoller> dro_poller __attribute__((init_priority(111))) ("dro_poller");


static Error cmd_calibrate_backlash(const char* v, AuthenticationLevel a, Channel& o) {
    for (auto const& m : ConfigurableModules()) {
        if (strcmp(m->name(), "dro_scales") == 0) {
            return static_cast<DroScales*>(m)->calibrateBacklash(v, a, o);
        }
    }
    return Error::Ok;
}

static Error cmd_dro_status(const char* v, AuthenticationLevel a, Channel& o) {
    for (auto const& m : ConfigurableModules()) {
        if (strcmp(m->name(), "dro_scales") == 0) {
            return static_cast<DroScales*>(m)->reportDroStatus(v, a, o);
        }
    }
    return Error::Ok;
}

UserCommand dro_cal_cmd(nullptr, "DRO/CalibrateBacklash", cmd_calibrate_backlash, nullptr);
UserCommand dro_stat_cmd(nullptr, "DRO/Status", cmd_dro_status, nullptr);

} // namespace

void dro_report_status(LogStream& msg) {
    if (s_dro) {
        s_dro->status_report_stream(msg);
    }
}

void dro_poll() {
    if (s_dro) {
        s_dro->poll();
    }
}