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
    float _xRes = 0.005f, _zRes = 0.005f, _xApproachFeed = 50.0f, _zApproachFeed = 50.0f, _preloadFactor = 0.75f;
    bool _xInvert = false, _zInvert = false, _wasMoving = false, _calibrating = false, _inLineTrim = false, _manualDirty = false, _zeroSyncPending = false, _forceWcsSync = false, _nvsSavePending = false, _persistTrim = true, _trimDirty = false;
    uint8_t _settleMode = 0;
    float _trimSameDirX = 0.0f, _trimRevDirX = 0.0f, _trimSameDirZ = 0.0f, _trimRevDirZ = 0.0f;
    int8_t _lastDirX = 0, _lastDirZ = 0;
    uint32_t _lastPollMs = 0, _idleSettleStartMs = 0, _manualMoveMs = 0;
    int64_t _accTicksX = 0, _accTicksZ = 0, _zeroTicksX = 0, _zeroTicksZ = 0;
    float _prevScaleX = 0.0f, _prevScaleZ = 0.0f, _accumManualX = 0.0f, _accumManualZ = 0.0f, _lastWcoX = 0.0f, _lastWcoZ = 0.0f;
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
    float getScaleMmX() const { return (_accTicksX - _zeroTicksX) * _xRes; }
    float getScaleMmZ() const { return (_accTicksZ - _zeroTicksZ) * _zRes; }
    float curWco(uint8_t ax) const { return gc_state.coord_system[ax] + gc_state.coord_offset[ax] + gc_state.tool_length_offset[ax]; }
    void recordWco() { _lastWcoX = curWco(X_AXIS); if (Axes::_numberAxis > Z_AXIS) _lastWcoZ = curWco(Z_AXIS); }
    void trackExternalWco() { float wx = curWco(X_AXIS), wz = (Axes::_numberAxis > Z_AXIS) ? curWco(Z_AXIS) : 0.0f; bool cx = std::fabs(wx - _lastWcoX) > 0.0001f, cz = (Axes::_numberAxis > Z_AXIS) && (std::fabs(wz - _lastWcoZ) > 0.0001f); if (!cx && !cz) return; steps_t cs[MAX_N_AXIS]; float mpos[MAX_N_AXIS]; get_steps(cs); steps_to_mpos(mpos, cs); if (cx) { _zeroTicksX = _accTicksX - (int64_t)llroundf((mpos[X_AXIS] - wx) / _xRes); _lastWcoX = wx; _prevScaleX = getScaleMmX(); } if (cz) { _zeroTicksZ = _accTicksZ - (int64_t)llroundf((mpos[Z_AXIS] - wz) / _zRes); _lastWcoZ = wz; _prevScaleZ = getScaleMmZ(); } }
    const char* settleModeStr() const {
        switch (_settleMode) { case 1: return "FEED"; case 2: return "G1_1AX"; case 3: return "OFF"; default: return "ALL"; }
    }
    void loadTrimNvs() {
#if defined(ESP32)
        Preferences p; if (p.begin("dro_trim", true)) {
            _persistTrim = p.getBool("pers", true);
            if (_persistTrim) {
                _settleMode = p.getUChar("smode", 0); if (_settleMode > 3) _settleMode = 0;
                _trimSameDirX = p.getFloat("sx", 0.0f); _trimRevDirX = p.getFloat("rx", 0.0f);
                _trimSameDirZ = p.getFloat("sz", 0.0f); _trimRevDirZ = p.getFloat("rz", 0.0f);
            } else {
                _settleMode = 3; _trimSameDirX = _trimRevDirX = _trimSameDirZ = _trimRevDirZ = 0.0f;
            }
            _xApproachFeed = p.getFloat("xaf", _xApproachFeed); _zApproachFeed = p.getFloat("zaf", _zApproachFeed); float pf = p.getFloat("prel", _preloadFactor); if (pf >= 0.60f && pf <= 1.00f) _preloadFactor = pf; p.end();
        }
#endif
    }
    void saveTrimNvs(bool force = false) {
#if defined(ESP32)
        if (!_persistTrim && !force) return;
        Preferences p; if (p.begin("dro_trim", false)) {
            p.putBool("pers", _persistTrim);
            p.putUChar("smode", _persistTrim ? _settleMode : 3);
            p.putFloat("sx", _persistTrim ? _trimSameDirX : 0.0f); p.putFloat("rx", _persistTrim ? _trimRevDirX : 0.0f);
            p.putFloat("sz", _persistTrim ? _trimSameDirZ : 0.0f); p.putFloat("rz", _persistTrim ? _trimRevDirZ : 0.0f);
            p.putFloat("xaf", _xApproachFeed); p.putFloat("zaf", _zApproachFeed); p.putFloat("prel", _preloadFactor); p.end(); _trimDirty = false;
        }
#endif
    }
    void applyManualDeltaToMotors(float dx, float dz) {
        if (!config->_axes) return;
        steps_t cs[MAX_N_AXIS]; get_steps(cs);
        steps_t dsx = motor_pos_to_steps(dx, X_AXIS), dsz = (Axes::_numberAxis > Z_AXIS) ? motor_pos_to_steps(dz, Z_AXIS) : 0;
        if (dsx != 0 || dsz != 0) { set_steps(X_AXIS, cs[X_AXIS] + dsx); if (Axes::_numberAxis > Z_AXIS) set_steps(Z_AXIS, cs[Z_AXIS] + dsz); plan_sync_position(); gc_sync_position(); }
    }
    void applyRamWcsToScales(bool saveNvs) {
        if (!config->_axes) return;
        steps_t cs[MAX_N_AXIS]; get_steps(cs); float mpos[MAX_N_AXIS]; steps_to_mpos(mpos, cs);
        auto ac = gc_state.modal.coord_select;
        gc_state.coord_system[X_AXIS] = mpos[X_AXIS] - getScaleMmX() - gc_state.coord_offset[X_AXIS] - gc_state.tool_length_offset[X_AXIS];
        if (Axes::_numberAxis > Z_AXIS) gc_state.coord_system[Z_AXIS] = mpos[Z_AXIS] - getScaleMmZ() - gc_state.coord_offset[Z_AXIS] - gc_state.tool_length_offset[Z_AXIS];
        gc_wco_changed(); recordWco(); plan_sync_position(); gc_sync_position();
        if (saveNvs) { coords[ac]->set(gc_state.coord_system); gc_ngc_changed(ac); _nvsSavePending = false; }
        else { _nvsSavePending = true; }
    }
    void syncActiveWcsToScales() { applyRamWcsToScales(state_is(State::Idle)); }
public:
    DroScales(const char* name) : ConfigurableModule(name), Module(name) { s_dro = this; }
    void group(Configuration::HandlerBase& h) override {
        h.item("x_a_pin", _xAPin); h.item("x_b_pin", _xBPin); h.item("x_resolution", _xRes, 0.0001f, 0.1f); h.item("x_invert", _xInvert);
        h.item("z_a_pin", _zAPin); h.item("z_b_pin", _zBPin); h.item("z_resolution", _zRes, 0.0001f, 0.1f); h.item("z_invert", _zInvert);
        h.item("x_approach_feed", _xApproachFeed, 5.0f, 1000.0f); h.item("z_approach_feed", _zApproachFeed, 5.0f, 1000.0f); h.item("preload_factor", _preloadFactor, 0.60f, 1.00f);
    }
    void init() override {
        loadTrimNvs();
#if defined(ESP32)
        bool okX = setupPcntUnit(_xAPin, _xBPin, _pcntX), okZ = setupPcntUnit(_zAPin, _zBPin, _pcntZ);
        recordWco(); if (okX || okZ) log_info("DRO Scales ready (X:" << (okX ? "OK" : "OFF") << " Z:" << (okZ ? "OK" : "OFF") << " FX" << _xApproachFeed << " FZ" << _zApproachFeed << ")");
#endif
    }
    void poll() override {
#if defined(ESP32)
        if (_forceWcsSync) { _forceWcsSync = false; applyRamWcsToScales(state_is(State::Idle)); } if (_nvsSavePending && state_is(State::Idle)) { _nvsSavePending = false; auto ac = gc_state.modal.coord_select; coords[ac]->set(gc_state.coord_system); gc_ngc_changed(ac); } if ((!_pcntX && !_pcntZ) || _calibrating || _inLineTrim) return;
        uint32_t now = millis(); if (now - _lastPollMs < 40) return; _lastPollMs = now;
        trackExternalWco(); readCounters(); float curX = getScaleMmX(), curZ = getScaleMmZ();
        if (state_is(State::Cycle) || state_is(State::Jog)) {
            _wasMoving = true; _manualDirty = false; _accumManualX = _accumManualZ = 0.0f; _idleSettleStartMs = 0; _prevScaleX = curX; _prevScaleZ = curZ;
        } else if (state_is(State::Idle)) {
            if (_wasMoving) { if (_idleSettleStartMs == 0) _idleSettleStartMs = now; else if (now - _idleSettleStartMs >= 200) { _wasMoving = false; _prevScaleX = curX; _prevScaleZ = curZ; if (_trimDirty && _persistTrim) saveTrimNvs(); } }
            else {
                float dmx = curX - _prevScaleX, dmz = curZ - _prevScaleZ;
                if (std::fabs(dmx) > 0.015f || std::fabs(dmz) > 0.015f) {
                    if (dmx > 0.015f) _lastDirX = 1; else if (dmx < -0.015f) _lastDirX = -1;
                    if (dmz > 0.015f) _lastDirZ = 1; else if (dmz < -0.015f) _lastDirZ = -1;
                    _accumManualX += dmx; _accumManualZ += dmz; _prevScaleX = curX; _prevScaleZ = curZ; _manualMoveMs = now; _manualDirty = true;
                } else if (_manualDirty && (now - _manualMoveMs >= 250)) {
                    _manualDirty = false; applyManualDeltaToMotors(_accumManualX, _accumManualZ); _accumManualX = _accumManualZ = 0.0f; syncActiveWcsToScales();
                } else if (_zeroSyncPending && (now - _manualMoveMs >= 150)) { _zeroSyncPending = false; syncActiveWcsToScales(); }
            }
        }
#endif
    }
    void status_report(Channel& out) override {
#if defined(ESP32)
        if (_pcntX || _pcntZ) out << "|DRO:" << String(getScaleMmX(), 3).c_str() << "," << String(getScaleMmZ(), 3).c_str();
#endif
    }
    void status_report_stream(LogStream& out) {
#if defined(ESP32)
        if (_pcntX || _pcntZ) out << "|DRO:" << String(getScaleMmX(), 3).c_str() << "," << String(getScaleMmZ(), 3).c_str();
#endif
    }
    void onLineEnd(const float* targetMpos, AxisMask axisWords, uint8_t motionMode) {
#if defined(ESP32)
        if (_calibrating || _inLineTrim || (!_pcntX && !_pcntZ)) return;
        if (_settleMode == 3) return;
        Motion m = static_cast<Motion>(motionMode);
        if (_settleMode == 1 && m == Motion::Seek) return;
        if (_settleMode == 2) {
            if (m != Motion::Linear) return;
            int axCnt = ((axisWords & (1 << X_AXIS)) ? 1 : 0) + ((axisWords & (1 << Z_AXIS)) ? 1 : 0);
            if (axCnt != 1) return;
        }
        protocol_buffer_synchronize(); if (sys.abort()) return;
        _inLineTrim = true;
        auto trimAxis = [&](uint8_t ax, float tgtMpos, float res, float appFeed, float& tSame, float& tRev, int8_t& lDir, auto getScaleFn) {
            if (!(axisWords & (1 << ax))) return;
            readCounters();
            float wco = gc_state.coord_system[ax] + gc_state.coord_offset[ax] + gc_state.tool_length_offset[ax];
            float targetWpos = tgtMpos - wco, err0 = targetWpos - getScaleFn();
            if (std::fabs(err0) <= res || std::fabs(err0) > 2.0f) { if (std::fabs(err0) > 0.0001f) lDir = (err0 > 0.0f) ? 1 : -1; return; }
            int8_t dir = (err0 > 0.0f) ? 1 : -1; bool isRev = (lDir != 0 && dir != lDir);
            float pred = isRev ? (_preloadFactor * tRev) : 0.0f, totalM = 0.0f; uint32_t t0 = millis();
            float trimFeed = std::min(appFeed, 18.0f);
            for (int iter = 0; iter < 5 && (millis() - t0) < 2000; iter++) {
                readCounters(); float err = targetWpos - getScaleFn();
                if (std::fabs(err) <= res || std::fabs(err) > 2.0f) break;
                if ((err > 0.0f ? 1 : -1) != dir) break;
                float move = (0.75f * err) + ((iter == 0) ? (dir * pred) : 0.0f); totalM += move;
                plan_line_data_t pl = {}; pl.feed_rate = trimFeed;
                float p[MAX_N_AXIS], t[MAX_N_AXIS]; steps_t c[MAX_N_AXIS];
                get_steps(c); steps_to_mpos(p, c); memcpy(t, p, sizeof(p)); t[ax] += move;
                mc_linear(t, &pl, p); protocol_buffer_synchronize();
                if (sys.abort()) break; delay(20);
            }
            readCounters();
            float actualMove = std::fabs((targetWpos - getScaleFn()) - err0);
            float slack = std::max(0.0f, std::min(1.5f, std::fabs(totalM) - actualMove));
            if (isRev && slack > 0.001f) { tRev = 0.8f * tRev + 0.2f * slack; _trimDirty = true; }
            lDir = dir;
        };
        if (_pcntX) trimAxis(X_AXIS, targetMpos[X_AXIS], _xRes, _xApproachFeed, _trimSameDirX, _trimRevDirX, _lastDirX, [&]() { return getScaleMmX(); });
        if (_pcntZ) trimAxis(Z_AXIS, targetMpos[Z_AXIS], _zRes, _zApproachFeed, _trimSameDirZ, _trimRevDirZ, _lastDirZ, [&]() { return getScaleMmZ(); });
        if (_pcntX && (axisWords & (1 << X_AXIS))) set_steps(X_AXIS, motor_pos_to_steps(targetMpos[X_AXIS], X_AXIS));
        if (_pcntZ && (axisWords & (1 << Z_AXIS))) set_steps(Z_AXIS, motor_pos_to_steps(targetMpos[Z_AXIS], Z_AXIS));
        plan_sync_position(); gc_sync_position(); _inLineTrim = false; readCounters(); _prevScaleX = getScaleMmX(); _prevScaleZ = getScaleMmZ();
#endif
    }
    Error setApproachFeedCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) { float f = atof(v); if (f >= 5.0f && f <= 1000.0f) { _xApproachFeed = _zApproachFeed = f; saveTrimNvs(); } }
        log_info_to(o, "DRO approach_feed = F" << String(_xApproachFeed, 1).c_str()); return Error::Ok;
    }
    Error resetTrimCmd(const char*, AuthenticationLevel, Channel& o) {
        _trimSameDirX = _trimRevDirX = _trimSameDirZ = _trimRevDirZ = 0.0f; saveTrimNvs();
        log_info_to(o, "DRO adaptive trims reset to 0"); return Error::Ok;
    }
    Error setCalibratingCmd(const char* v, AuthenticationLevel, Channel&) { _calibrating = (v && atoi(v) != 0); return Error::Ok; }
    Error zeroScalesCmd(const char* v, AuthenticationLevel, Channel& o) {
        readCounters(); float tx = 0.0f, tz = 0.0f; bool sx = false, sz = false;
        if (!v || !*v || strcasecmp(v, "ALL") == 0) { sx = sz = true; }
        else if (v[0] == 'X' || v[0] == 'x') { sx = true; if (v[1] == '=') tx = atof(v + 2); }
        else if (v[0] == 'Z' || v[0] == 'z') { sz = true; if (v[1] == '=') tz = atof(v + 2); }
        else return Error::InvalidValue;
        if (sx) _zeroTicksX = _accTicksX - (int64_t)llroundf(tx / _xRes);
        if (sz) _zeroTicksZ = _accTicksZ - (int64_t)llroundf(tz / _zRes);
        _prevScaleX = getScaleMmX(); _prevScaleZ = getScaleMmZ(); _accumManualX = _accumManualZ = 0.0f; _manualDirty = false; _zeroSyncPending = false; _forceWcsSync = true;
        log_info_to(o, "[ZERO] X=" << String(getScaleMmX(), 3).c_str() << " Z=" << String(getScaleMmZ(), 3).c_str()); return Error::Ok;
    }
    Error setSettleModeCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) {
            if (strcasecmp(v, "ALL") == 0 || strcmp(v, "0") == 0) _settleMode = 0;
            else if (strcasecmp(v, "FEED") == 0 || strcmp(v, "1") == 0) _settleMode = 1;
            else if (strcasecmp(v, "G1_1AX") == 0 || strcmp(v, "2") == 0) _settleMode = 2;
            else if (strcasecmp(v, "OFF") == 0 || strcmp(v, "3") == 0) _settleMode = 3;
            else return Error::InvalidValue;
            saveTrimNvs();
        }
        log_info_to(o, "DRO settle = " << settleModeStr() << " persist = " << (_persistTrim ? "1" : "0")); return Error::Ok;
    }
    Error setPersistCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) { _persistTrim = (atoi(v) != 0); saveTrimNvs(true); }
        log_info_to(o, "DRO persist = " << (_persistTrim ? "1" : "0")); return Error::Ok;
    }
    Error setPreloadCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) {
            float pf = atof(v);
            if (pf < 0.60f || pf > 1.00f) return Error::InvalidValue;
            _preloadFactor = pf;
            saveTrimNvs();
        }
        log_info_to(o, "DRO preload = " << String(_preloadFactor, 2).c_str()); return Error::Ok;
    }
    Error reportDroStatus(const char*, AuthenticationLevel, Channel& o) {
        readCounters(); log_info_to(o, "DRO X=" << String(getScaleMmX(), 3).c_str() << " (" << String(_trimSameDirX, 3).c_str() << "/" << String(_trimRevDirX, 3).c_str()
            << ") F" << String(_xApproachFeed, 0).c_str() << " Z=" << String(getScaleMmZ(), 3).c_str() << " (" << String(_trimSameDirZ, 3).c_str() << "/" << String(_trimRevDirZ, 3).c_str()
            << ") F" << String(_zApproachFeed, 0).c_str() << " Settle=" << settleModeStr() << " Persist=" << (_persistTrim ? "1" : "0") << " Preload=" << String(_preloadFactor, 2).c_str()); return Error::Ok;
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
static Error cmd_dro_settle(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setSettleModeCmd(v, a, o) : Error::Ok; }
static Error cmd_dro_persist(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setPersistCmd(v, a, o) : Error::Ok; }
static Error cmd_dro_preload(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setPreloadCmd(v, a, o) : Error::Ok; }
UserCommand dro_cal_flag_cmd(nullptr, "DRO/Calibrating", cmd_set_calibrating, nullptr);
UserCommand dro_zero_cmd(nullptr, "DRO/Zero", cmd_dro_zero, anyState, WG, false, false);
UserCommand dro_stat_cmd(nullptr, "DRO/Status", cmd_dro_status, nullptr);
UserCommand dro_feed_cmd(nullptr, "DRO/ApproachFeed", cmd_approach_feed, nullptr);
UserCommand dro_reset_trim_cmd(nullptr, "DRO/ResetTrim", cmd_reset_trim, nullptr);
UserCommand dro_settle_cmd(nullptr, "DRO/Settle", cmd_dro_settle, nullptr);
UserCommand dro_persist_cmd(nullptr, "DRO/Persist", cmd_dro_persist, nullptr);
UserCommand dro_preload_cmd(nullptr, "DRO/Preload", cmd_dro_preload, nullptr);
}
void dro_report_status(LogStream& msg) { if (s_dro) s_dro->status_report_stream(msg); }
void dro_poll() { if (s_dro) s_dro->poll(); }
void dro_on_line_end(const float* targetMpos, AxisMask axisWords, uint8_t motionMode) { if (s_dro) s_dro->onLineEnd(targetMpos, axisWords, motionMode); }
