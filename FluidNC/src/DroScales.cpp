#include "Module.h"
#include "Pin.h"
#include "System.h"
#include "Stepper.h"
#include "Planner.h"
#include "MotionControl.h"
#include "Protocol.h"
#include "GCode.h"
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
    int8_t _lastDirX = 0;
    int8_t _lastDirZ = 0;
    int32_t _lastSyncedStepsX = 0;
    int32_t _lastSyncedStepsZ = 0;
    uint32_t _lastPollMs = 0;
    uint32_t _idleSettleStartMs = 0;
    bool _wasMoving = false;
    float _startMposX = 0.0f;
    float _startMposZ = 0.0f;
    float _startScaleX = 0.0f;
    float _startScaleZ = 0.0f;
    bool _calibrating = false; // <-- Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р Р‹Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р Р†Р вЂљРЎСљР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р РЋРІвЂћСћР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В°Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В»Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂє: Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂєР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В±Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В°Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р’В Р В Р РЏР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В»Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’Вµ Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В Р Р‹Р Р†Р вЂљРЎвЂќР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В»Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В°Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В° Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В РІР‚в„ўР вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р Р‹Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В Р Р‹Р Р†РІР‚С›РЎС›Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂє if
    int64_t _accTicksX = 0;
    int64_t _accTicksZ = 0;
    int64_t _zeroTicksX = 0;
    int64_t _zeroTicksZ = 0;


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

    float getScaleMmX() const { return (_accTicksX - _zeroTicksX) * _xRes; }
    float getScaleMmZ() const { return (_accTicksZ - _zeroTicksZ) * _zRes; }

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

        bool wcoCleared = false;
        auto activeCoord = gc_state.modal.coord_select;
        if (std::fabs(gc_state.coord_offset[X_AXIS]) > 0.0001f ||
            std::fabs(gc_state.coord_system[X_AXIS]) > 0.0001f ||
            (Axes::_numberAxis > Z_AXIS && (std::fabs(gc_state.coord_offset[Z_AXIS]) > 0.0001f || std::fabs(gc_state.coord_system[Z_AXIS]) > 0.0001f))) {
            gc_state.coord_offset[X_AXIS] = 0.0f;
            gc_state.coord_system[X_AXIS] = 0.0f;
            if (Axes::_numberAxis > Z_AXIS) {
                gc_state.coord_offset[Z_AXIS] = 0.0f;
                gc_state.coord_system[Z_AXIS] = 0.0f;
            }
            float zeroCoord[MAX_N_AXIS] = { 0.0f };
            coords[CoordIndex::G92]->set(zeroCoord);
            coords[activeCoord]->set(zeroCoord);
            wcoCleared = true;
        }

        if (sx != _lastSyncedStepsX || sz != _lastSyncedStepsZ || wcoCleared) {
            set_steps(X_AXIS, sx);
            if (Axes::_numberAxis > Z_AXIS) {
                set_steps(Z_AXIS, sz);
            }
            if (wcoCleared) {
                gc_wco_changed();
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
        if (_calibrating) return; // <-- Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р Р‹Р РЋРЎСџР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р РЋРІвЂћСћР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р Р‹Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂє Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р Р‹Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р Р†РІР‚С›РІР‚вЂњР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р РЋРЎвЂєР В Р вЂ Р В РІР‚С™Р вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В°: Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В±Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В»Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂєР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎС™Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р РЋРІвЂћСћР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎв„ўР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В Р Р‹Р Р†Р вЂљРЎвЂќР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂєР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂєР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎв„ўР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р Р†РІР‚С›РІР‚вЂњ Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р Р‹Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В РІР‚в„ўР вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р РЋРІвЂћСћР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂєР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В·Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В°Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р Р†РІР‚С›РІР‚вЂњ Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В HardStop Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В¦Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В° Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р РЋРІвЂћСћР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В РІР‚в„ўР вЂ™Р’ВР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р’В Р В Р РЏ Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В°Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р вЂ Р В РІР‚С™Р вЂ™Р’В Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В Р Р‹Р Р†РІР‚С›РЎС›Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р В Р вЂ№Р В Р вЂ Р В РІР‚С™Р РЋРЎвЂєР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В Р Р‹Р Р†РІР‚С›РЎС›Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’ВµР В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р вЂ™Р’В Р В Р Р‹Р Р†Р вЂљРЎС™Р В Р’В Р вЂ™Р’В Р В Р’В Р В РІР‚в„–Р В Р’В Р В РІР‚В Р В Р’В Р Р†Р вЂљРЎв„ўР В Р Р‹Р Р†РІР‚С›РЎС›Р В Р’В Р вЂ™Р’В Р В РІР‚в„ўР вЂ™Р’В Р В Р’В Р Р†Р вЂљРІвЂћСћР В РІР‚в„ўР вЂ™Р’В°

        uint32_t now = millis();
        if (now - _lastPollMs < 40) return;
        _lastPollMs = now;

        readCounters();

        if (state_is(State::Cycle) || state_is(State::Jog)) {
            _wasMoving = true;
            _idleSettleStartMs = 0;
        } else if (state_is(State::Idle)) {
            if (_wasMoving) {
                if (_idleSettleStartMs == 0) {
                    _idleSettleStartMs = now;
                } else if (now - _idleSettleStartMs >= 150) {
                    _wasMoving = false;
                    // syncMachineToScales removed: UI uses |DRO directly without touching planner
                }
            } else {
                // syncMachineToScales removed: UI uses |DRO directly without touching planner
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
            protocol_buffer_synchronize();
            delay(250);
            readCounters();
        };

        auto runAxisTest = [&](char axisChar, float& outBacklash, bool hasScale, auto getScaleFn) {
            if (!hasScale) return;
            log_info_to(out, "Calibrating axis " << axisChar << "...");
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
                log_info_to(out, "  " << axisChar << " cycle " << (i + 1) << "/3: bl-=" << String(blNeg, 3).c_str() << " bl+=" << String(blPos, 3).c_str());
            }

            moveAndWait(axisChar, -1.0f);
            execute_line("G90", out, auth_level, false);
            delay(50);

            outBacklash = (validSamples > 0) ? (sumBl / validSamples) : 0.0f;
        };

        runAxisTest('Z', _backlashZ, _pcntZ != nullptr, [&]() { return getScaleMmZ(); });
        runAxisTest('X', _backlashX, _pcntX != nullptr, [&]() { return getScaleMmX(); });

        _calibrating = false;
        saveBacklashNvs();
        // syncMachineToScales removed: UI uses |DRO directly without touching planner

        log_info_to(out, "Backlash (3x avg) -> X: " << String(_backlashX, 3).c_str()
                         << " mm, Z: " << String(_backlashZ, 3).c_str() << " mm");
#endif
        return Error::Ok;
    }

    void applyBacklash(float* target, plan_line_data_t* pl_data, float* position) {
#if defined(ESP32)
        if (_calibrating) return;
        float dx = target[X_AXIS] - position[X_AXIS];
        float dz = (Axes::_numberAxis > Z_AXIS) ? (target[Z_AXIS] - position[Z_AXIS]) : 0.0f;

        int8_t dirX = (dx > 0.0005f) ? 1 : ((dx < -0.0005f) ? -1 : 0);
        int8_t dirZ = (dz > 0.0005f) ? 1 : ((dz < -0.0005f) ? -1 : 0);

        if (dirX != 0 && _lastDirX != 0 && dirX != _lastDirX && _backlashX > 0.0005f) {
            target[X_AXIS] += dirX * _backlashX;
        }
        if (dirZ != 0 && _lastDirZ != 0 && dirZ != _lastDirZ && _backlashZ > 0.0005f) {
            target[Z_AXIS] += dirZ * _backlashZ;
        }

        if (dirX != 0) _lastDirX = dirX;
        if (dirZ != 0) _lastDirZ = dirZ;
#endif
    }

    Error setBacklashCmd(const char* value, AuthenticationLevel auth_level, Channel& out) {
#if defined(ESP32)
        if (value && *value) {
            float bx = _backlashX, bz = _backlashZ;
            if (sscanf(value, "%f,%f", &bx, &bz) >= 1) {
                _backlashX = std::max(0.0f, std::min(5.0f, bx));
                _backlashZ = std::max(0.0f, std::min(5.0f, bz));
                saveBacklashNvs();
            }
        }
        log_info_to(out, "Backlash saved -> X: " << String(_backlashX, 3).c_str() << " mm, Z: " << String(_backlashZ, 3).c_str() << " mm");
#endif
        return Error::Ok;
    }

    Error setCalibratingCmd(const char* value, AuthenticationLevel auth_level, Channel& out) {
#if defined(ESP32)
        _calibrating = (value && atoi(value) != 0);
        if (_calibrating) {        }
#endif
        return Error::Ok;
    }

    Error zeroScalesCmd(const char* value, AuthenticationLevel auth_level, Channel& out) {
#if defined(ESP32)
        readCounters();
        float curX = getScaleMmX();
        float curZ = getScaleMmZ();
        float targetX = 0.0f;
        float targetZ = 0.0f;
        bool setX = false;
        bool setZ = false;

        if (!value || *value == '\0' || strcasecmp(value, "ALL") == 0) {
            setX = true;
            setZ = true;
        } else if (value[0] == 'X' || value[0] == 'x') {
            setX = true;
            if (value[1] == '=') targetX = atof(value + 2);
        } else if (value[0] == 'Z' || value[0] == 'z') {
            setZ = true;
            if (value[1] == '=') targetZ = atof(value + 2);
        } else {
            return Error::InvalidValue;
        }

        if (setX) {            int64_t targetTicksX = (int64_t)llroundf(targetX / _xRes);
            _zeroTicksX = _accTicksX - targetTicksX;
        }
        if (setZ) {            int64_t targetTicksZ = (int64_t)llroundf(targetZ / _zRes);
            _zeroTicksZ = _accTicksZ - targetTicksZ;
        }
        log_info_to(out, "[ZERO] arg='" << (value ? value : "") << "' accX=" << (long)_accTicksX << " zeroX=" << (long)_zeroTicksX << " -> X=" << String(getScaleMmX(), 3).c_str()
                 << " | accZ=" << (long)_accTicksZ << " zeroZ=" << (long)_zeroTicksZ << " -> Z=" << String(getScaleMmZ(), 3).c_str());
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

static Error cmd_set_backlash(const char* v, AuthenticationLevel a, Channel& o) {
    if (s_dro) return s_dro->setBacklashCmd(v, a, o);
    return Error::Ok;
}

static Error cmd_set_calibrating(const char* v, AuthenticationLevel a, Channel& o) {
    if (s_dro) return s_dro->setCalibratingCmd(v, a, o);
    return Error::Ok;
}

UserCommand dro_set_bl_cmd(nullptr, "DRO/SetBacklash", cmd_set_backlash, nullptr);
UserCommand dro_cal_flag_cmd(nullptr, "DRO/Calibrating", cmd_set_calibrating, nullptr);
UserCommand dro_cal_cmd(nullptr, "DRO/CalibrateBacklash", cmd_calibrate_backlash, nullptr);
static Error cmd_dro_zero(const char* v, AuthenticationLevel a, Channel& o) {
    if (s_dro) return s_dro->zeroScalesCmd(v, a, o);
    return Error::Ok;
}

UserCommand dro_zero_cmd(nullptr, "DRO/Zero", cmd_dro_zero, nullptr);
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

void dro_apply_backlash(float* target, plan_line_data_t* pl_data, float* position) {
    if (s_dro) {
        s_dro->applyBacklash(target, pl_data, position);
    }
}