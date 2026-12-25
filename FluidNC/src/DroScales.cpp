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
namespace { class DroScales; }
static DroScales* s_dro = nullptr;
namespace {
class DroScales : public ConfigurableModule, public Module {
private:
    Pin _xAPin, _xBPin, _zAPin, _zBPin;
    float _xRes = 0.005f, _zRes = 0.005f, _approachFeed = 50.0f;
    bool _xInvert = false, _zInvert = false, _wasMoving = false, _wasHoming = false, _calibrating = false, _inLineTrim = false, _manualDirty = false;
    float _trimSameDirX = 0.0f, _trimRevDirX = 0.0f, _trimSameDirZ = 0.0f, _trimRevDirZ = 0.0f;
    int8_t _lastDirX = 0, _lastDirZ = 0;
    uint32_t _lastPollMs = 0, _idleSettleStartMs = 0, _manualMoveMs = 0;
    int64_t _accTicksX = 0, _accTicksZ = 0, _homeTicksX = 0, _homeTicksZ = 0;
    float _prevMachX = 0.0f, _prevMachZ = 0.0f, _accumManualX = 0.0f, _accumManualZ = 0.0f;
#if defined(ESP32)
    pcnt_unit_handle_t _pcntX = nullptr, _pcntZ = nullptr;
    int _prevCountX = 0, _prevCountZ = 0;
    bool setupPcntUnit(Pin& pinA, Pin& pinB, pcnt_unit_handle_t& unit) {
        if (pinA.undefined() || pinB.undefined()) return false;
        int gpioA = pinA.getNative(Pin::Capabilities::Input), gpioB = pinB.getNative(Pin::Capabilities::Input);
        pcnt_unit_config_t ucfg = { .low_limit = -30000, .high_limit = 30000 };
        if (pcnt_new_unit(&ucfg, &unit) != ESP_OK) return false;
        pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = 1500 };
        pcnt_unit_set_glitch_filter(unit, &fcfg);
        pcnt_chan_config_t ca = { .edge_gpio_num = gpioA, .level_gpio_num = gpioB }, cb = { .edge_gpio_num = gpioB, .level_gpio_num = gpioA };
        pcnt_channel_handle_t cha = nullptr, chb = nullptr;
        pcnt_new_channel(unit, &ca, &cha); pcnt_new_channel(unit, &cb, &chb);
        pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
        pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
        pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
        pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
        pcnt_unit_enable(unit); pcnt_unit_clear_count(unit); pcnt_unit_start(unit);
        return true;
    }
#endif
    void readCounters() {
#if defined(ESP32)
        if (_pcntX) { int c = 0; pcnt_unit_get_count(_pcntX, &c); int d = c - _prevCountX; _prevCountX = c; if (std::abs(c) > 20000) { pcnt_unit_clear_count(_pcntX); _prevCountX = 0; } _accTicksX += _xInvert ? -d : d; }
        if (_pcntZ) { int c = 0; pcnt_unit_get_count(_pcntZ, &c); int d = c - _prevCountZ; _prevCountZ = c; if (std::abs(c) > 20000) { pcnt_unit_clear_count(_pcntZ); _prevCountZ = 0; } _accTicksZ += _zInvert ? -d : d; }
#endif
    }
    float getMachMmX() const { return (_accTicksX - _homeTicksX) * _xRes; }
    float getMachMmZ() const { return (_accTicksZ - _homeTicksZ) * _zRes; }
    float getAxisWco(uint8_t ax) const { return gc_state.coord_system[ax] + gc_state.coord_offset[ax] + gc_state.tool_length_offset[ax]; }
    float getScaleWposX() const { return getMachMmX() - getAxisWco(X_AXIS); }
    float getScaleWposZ() const { return (Axes::_numberAxis > Z_AXIS) ? (getMachMmZ() - getAxisWco(Z_AXIS)) : getMachMmZ(); }
    void alignScaleMachToMpos() {
        readCounters();
        steps_t cs[MAX_N_AXIS]; get_steps(cs); float mpos[MAX_N_AXIS]; steps_to_mpos(mpos, cs);
        _homeTicksX = _accTicksX - (int64_t)llroundf(mpos[X_AXIS] / _xRes);
        if (Axes::_numberAxis > Z_AXIS) _homeTicksZ = _accTicksZ - (int64_t)llroundf(mpos[Z_AXIS] / _zRes);
        _prevMachX = getMachMmX(); _prevMachZ = getMachMmZ();
    }
    void loadTrimNvs() {
#if defined(ESP32)
        Preferences p; if (p.begin("dro_trim", true)) { _trimSameDirX = p.getFloat("sx", 0.0f); _trimRevDirX = p.getFloat("rx", 0.0f); _trimSameDirZ = p.getFloat("sz", 0.0f); _trimRevDirZ = p.getFloat("rz", 0.0f); _approachFeed = p.getFloat("af", _approachFeed); p.end(); }
#endif
    }
    void saveTrimNvs() {
#if defined(ESP32)
        Preferences p; if (p.begin("dro_trim", false)) { p.putFloat("sx", _trimSameDirX); p.putFloat("rx", _trimRevDirX); p.putFloat("sz", _trimSameDirZ); p.putFloat("rz", _trimRevDirZ); p.putFloat("af", _approachFeed); p.end(); }
#endif
    }
    void applyManualDeltaToMotors(float dx, float dz) {
        if (!config->_axes) return;
        steps_t cs[MAX_N_AXIS]; get_steps(cs);
        steps_t dsx = motor_pos_to_steps(dx, X_AXIS), dsz = (Axes::_numberAxis > Z_AXIS) ? motor_pos_to_steps(dz, Z_AXIS) : 0;
        if (dsx != 0 || dsz != 0) { set_steps(X_AXIS, cs[X_AXIS] + dsx); if (Axes::_numberAxis > Z_AXIS) set_steps(Z_AXIS, cs[Z_AXIS] + dsz); plan_sync_position(); gc_sync_position(); }
    }
public:
    DroScales(const char* name) : ConfigurableModule(name), Module(name) { s_dro = this; }
    void group(Configuration::HandlerBase& h) override {
        h.item("x_a_pin", _xAPin); h.item("x_b_pin", _xBPin); h.item("x_resolution", _xRes, 0.0001f, 0.1f); h.item("x_invert", _xInvert);
        h.item("z_a_pin", _zAPin); h.item("z_b_pin", _zBPin); h.item("z_resolution", _zRes, 0.0001f, 0.1f); h.item("z_invert", _zInvert);
        h.item("approach_feed", _approachFeed, 5.0f, 1000.0f);
    }
    void init() override {
        loadTrimNvs();
#if defined(ESP32)
        bool okX = setupPcntUnit(_xAPin, _xBPin, _pcntX), okZ = setupPcntUnit(_zAPin, _zBPin, _pcntZ);
        if (okX || okZ) { alignScaleMachToMpos(); log_info("DRO Scales ready (X:" << (okX ? "OK" : "OFF") << " Z:" << (okZ ? "OK" : "OFF") << " F" << _approachFeed << ")"); }
#endif
    }
    void poll() override {
#if defined(ESP32)
        if ((!_pcntX && !_pcntZ) || _calibrating || _inLineTrim) return;
        uint32_t now = millis(); if (now - _lastPollMs < 40) return; _lastPollMs = now;
        readCounters(); float curX = getMachMmX(), curZ = getMachMmZ();
        if (state_is(State::Homing)) { _wasHoming = true; _wasMoving = true; _manualDirty = false; _accumManualX = _accumManualZ = 0.0f; }
        else if (state_is(State::Cycle) || state_is(State::Jog)) { _wasMoving = true; _manualDirty = false; _accumManualX = _accumManualZ = 0.0f; _idleSettleStartMs = 0; _prevMachX = curX; _prevMachZ = curZ; }
        else if (state_is(State::Idle)) {
            if (_wasHoming) { _wasHoming = false; _wasMoving = false; alignScaleMachToMpos(); }
            else if (_wasMoving) { if (_idleSettleStartMs == 0) _idleSettleStartMs = now; else if (now - _idleSettleStartMs >= 200) { _wasMoving = false; _prevMachX = curX; _prevMachZ = curZ; } }
            else {
                float dmx = curX - _prevMachX, dmz = curZ - _prevMachZ;
                if (std::fabs(dmx) > 0.015f || std::fabs(dmz) > 0.015f) {
                    if (dmx > 0.015f) _lastDirX = 1; else if (dmx < -0.015f) _lastDirX = -1;
                    if (dmz > 0.015f) _lastDirZ = 1; else if (dmz < -0.015f) _lastDirZ = -1;
                    _accumManualX += dmx; _accumManualZ += dmz; _prevMachX = curX; _prevMachZ = curZ; _manualMoveMs = now; _manualDirty = true;
                } else if (_manualDirty && (now - _manualMoveMs >= 250)) {
                    _manualDirty = false; applyManualDeltaToMotors(_accumManualX, _accumManualZ); _accumManualX = _accumManualZ = 0.0f;
                }
            }
        }
#endif
    }
    void status_report(Channel& out) override {
#if defined(ESP32)
        if (_pcntX || _pcntZ) out << "|DRO:" << String(getScaleWposX(), 3).c_str() << "," << String(getScaleWposZ(), 3).c_str();
#endif
    }
    void status_report_stream(LogStream& out) {
#if defined(ESP32)
        if (_pcntX || _pcntZ) out << "|DRO:" << String(getScaleWposX(), 3).c_str() << "," << String(getScaleWposZ(), 3).c_str();
#endif
    }
    void onLineEnd(const float* targetMpos, AxisMask axisWords) {
#if defined(ESP32)
        if (_calibrating || _inLineTrim || (!_pcntX && !_pcntZ)) return;
        protocol_buffer_synchronize(); if (sys.abort()) return;
        _inLineTrim = true;
        auto trimAxis = [&](uint8_t ax, float tgtMpos, float res, float& tSame, float& tRev, int8_t& lDir, auto getWScaleFn) {
            if (!(axisWords & (1 << ax))) return;
            readCounters(); float targetWpos = tgtMpos - getAxisWco(ax), err0 = targetWpos - getWScaleFn();
            if (std::fabs(err0) <= res || std::fabs(err0) > 2.5f) { if (std::fabs(err0) > 0.0001f) lDir = (err0 > 0.0f) ? 1 : -1; return; }
            int8_t dir = (err0 > 0.0f) ? 1 : -1; bool isRev = (lDir != 0 && dir != lDir);
            float pred = isRev ? tRev : tSame, totalM = 0.0f; uint32_t t0 = millis();
            for (int iter = 0; iter < 6 && (millis() - t0) < 2000; iter++) {
                readCounters(); float err = targetWpos - getWScaleFn();
                if (std::fabs(err) <= res || std::fabs(err) > 2.5f) break;
                float move = err + ((iter == 0) ? (dir * pred) : 0.0f); totalM += move;
                plan_line_data_t pl = {}; pl.feed_rate = (iter == 0) ? _approachFeed : std::max(15.0f, _approachFeed * 0.5f);
                float p[MAX_N_AXIS], t[MAX_N_AXIS]; steps_t c[MAX_N_AXIS];
                get_steps(c); steps_to_mpos(p, c); memcpy(t, p, sizeof(p)); t[ax] += move;
                mc_linear(t, &pl, p); protocol_buffer_synchronize();
                if (sys.abort()) break; delay(20);
            }
            readCounters();
            float actualMove = std::fabs((targetWpos - getWScaleFn()) - err0);
            float slack = std::max(0.0f, std::min(1.5f, std::fabs(totalM) - actualMove));
            if (slack > 0.001f) { if (isRev) tRev = 0.7f * tRev + 0.3f * slack; else tSame = 0.7f * tSame + 0.3f * slack; }
            lDir = dir;
        };
        if (_pcntX) trimAxis(X_AXIS, targetMpos[X_AXIS], _xRes, _trimSameDirX, _trimRevDirX, _lastDirX, [&]() { return getScaleWposX(); });
        if (_pcntZ) trimAxis(Z_AXIS, targetMpos[Z_AXIS], _zRes, _trimSameDirZ, _trimRevDirZ, _lastDirZ, [&]() { return getScaleWposZ(); });
        plan_sync_position(); gc_sync_position(); _inLineTrim = false; readCounters(); _prevMachX = getMachMmX(); _prevMachZ = getMachMmZ();
#endif
    }
    Error setApproachFeedCmd(const char* v, AuthenticationLevel, Channel& o) { if (v && *v) { float f = atof(v); if (f >= 5.0f && f <= 1000.0f) { _approachFeed = f; saveTrimNvs(); } } log_info_to(o, "DRO approach_feed = F" << String(_approachFeed, 1).c_str()); return Error::Ok; }
    Error resetTrimCmd(const char*, AuthenticationLevel, Channel& o) { _trimSameDirX = _trimRevDirX = _trimSameDirZ = _trimRevDirZ = 0.0f; saveTrimNvs(); log_info_to(o, "DRO adaptive trims reset to 0"); return Error::Ok; }
    Error setCalibratingCmd(const char* v, AuthenticationLevel, Channel&) { _calibrating = (v && atoi(v) != 0); return Error::Ok; }
    Error zeroScalesCmd(const char*, AuthenticationLevel, Channel& o) { alignScaleMachToMpos(); log_info_to(o, "[DRO] Mach aligned to MPos"); return Error::Ok; }
    Error reportDroStatus(const char*, AuthenticationLevel, Channel& o) {
        readCounters(); log_info_to(o, "DRO W=" << String(getScaleWposX(), 3).c_str() << "," << String(getScaleWposZ(), 3).c_str()
            << " Mach=" << String(getMachMmX(), 3).c_str() << "," << String(getMachMmZ(), 3).c_str() << " F" << String(_approachFeed, 0).c_str()); return Error::Ok;
    }
};
class DroPoller : public Module { public: DroPoller(const char* n) : Module(n) {} void poll() override { if (s_dro) s_dro->poll(); } void status_report(Channel& o) override { if (s_dro) s_dro->status_report(o); } };
ConfigurableModuleFactory::InstanceBuilder<DroScales> dro_module __attribute__((init_priority(110))) ("dro_scales");
ModuleFactory::InstanceBuilder<DroPoller> dro_poller __attribute__((init_priority(111))) ("dro_poller");
static Error cmd_dro_status(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->reportDroStatus(v, a, o) : Error::Ok; }
static Error cmd_set_calibrating(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setCalibratingCmd(v, a, o) : Error::Ok; }
static Error cmd_dro_zero(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->zeroScalesCmd(v, a, o) : Error::Ok; }
static Error cmd_approach_feed(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setApproachFeedCmd(v, a, o) : Error::Ok; }
static Error cmd_reset_trim(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->resetTrimCmd(v, a, o) : Error::Ok; }
UserCommand dro_cal_flag_cmd(nullptr, "DRO/Calibrating", cmd_set_calibrating, nullptr);
UserCommand dro_zero_cmd(nullptr, "DRO/Zero", cmd_dro_zero, nullptr);
UserCommand dro_stat_cmd(nullptr, "DRO/Status", cmd_dro_status, nullptr);
UserCommand dro_feed_cmd(nullptr, "DRO/ApproachFeed", cmd_approach_feed, nullptr);
UserCommand dro_reset_trim_cmd(nullptr, "DRO/ResetTrim", cmd_reset_trim, nullptr);
}
void dro_report_status(LogStream& msg) { if (s_dro) s_dro->status_report_stream(msg); }
void dro_poll() { if (s_dro) s_dro->poll(); }
void dro_on_line_end(const float* targetMpos, AxisMask axisWords) { if (s_dro) s_dro->onLineEnd(targetMpos, axisWords); }
