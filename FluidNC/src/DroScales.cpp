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
#include "Machine/Axes.h"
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
    float _xRes = 0.005f, _zRes = 0.005f, _xApproachFeed = 50.0f, _zApproachFeed = 50.0f, _preloadFactor = 0.75f, _preloadFeed = 150.0f;
    bool _xInvert = false, _zInvert = false, _wasMoving = false, _calibrating = false, _inLineTrim = false, _manualDirty = false, _zeroSyncPending = false, _forceWcsSync = false, _nvsSavePending = false, _persistTrim = true, _trimDirty = false, _refCheckNeeded = false, _holdCaptured = false;
    uint8_t _settleMode = 0, _settleIters = 3;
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
    void trackExternalWco() { float wx = curWco(X_AXIS), wz = (Axes::_numberAxis > Z_AXIS) ? curWco(Z_AXIS) : 0.0f; bool cx = std::fabs(wx - _lastWcoX) > 0.0001f, cz = (Axes::_numberAxis > Z_AXIS) && (std::fabs(wz - _lastWcoZ) > 0.0001f); if (!cx && !cz) return; steps_t cs[MAX_N_AXIS]; float mpos[MAX_N_AXIS]; get_steps(cs); steps_to_mpos(mpos, cs); if (cx) { _zeroTicksX = _accTicksX - (int64_t)llroundf((mpos[X_AXIS] - wx) / _xRes); _lastWcoX = wx; _prevScaleX = getScaleMmX(); _refCheckNeeded = false; } if (cz) { _zeroTicksZ = _accTicksZ - (int64_t)llroundf((mpos[Z_AXIS] - wz) / _zRes); _lastWcoZ = wz; _prevScaleZ = getScaleMmZ(); _refCheckNeeded = false; } }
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
            _xApproachFeed = p.getFloat("xaf", _xApproachFeed); _zApproachFeed = p.getFloat("zaf", _zApproachFeed); float pf = p.getFloat("prel", _preloadFactor); if (pf >= 0.60f && pf <= 1.00f) _preloadFactor = pf; float plf = p.getFloat("plf", _preloadFeed); if (plf >= 10.0f && plf <= 2000.0f) _preloadFeed = plf; uint8_t si = p.getUChar("sit", _settleIters); if (si >= 1 && si <= 5) _settleIters = si; p.end();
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
            p.putFloat("xaf", _xApproachFeed); p.putFloat("zaf", _zApproachFeed); p.putFloat("prel", _preloadFactor); p.putFloat("plf", _preloadFeed); p.putUChar("sit", _settleIters); p.end(); _trimDirty = false, _refCheckNeeded = false, _holdCaptured = false;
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
        h.item("x_approach_feed", _xApproachFeed, 5.0f, 1000.0f); h.item("z_approach_feed", _zApproachFeed, 5.0f, 1000.0f); h.item("preload_factor", _preloadFactor, 0.60f, 1.00f); h.item("preload_feed", _preloadFeed, 10.0f, 2000.0f); h.item("settle_iters", _settleIters, 1, 5);
    }
    void init() override {
        loadTrimNvs();
#if defined(ESP32)
        bool okX = setupPcntUnit(_xAPin, _xBPin, _pcntX), okZ = setupPcntUnit(_zAPin, _zBPin, _pcntZ);
        recordWco(); if (okX || okZ) log_info("DRO Scales ready (X:" << (okX ? "OK" : "OFF") << " Z:" << (okZ ? "OK" : "OFF") << " FX" << _xApproachFeed << " FZ" << _zApproachFeed << ")");
#endif
    }
    float _holdScaleX = 0.0f, _holdScaleZ = 0.0f, _holdWposX = 0.0f, _holdWposZ = 0.0f, _holdMposX = 0.0f, _holdMposZ = 0.0f, _holdCorrX = 0.0f;
    steps_t _holdStepsX = 0, _holdStepsZ = 0;

    void captureHoldState(float curX, float curZ) {
        _holdCaptured = true;
        _holdCorrX = 0.0f;
        _holdScaleX = curX;
        _holdScaleZ = curZ;
        steps_t cs[MAX_N_AXIS]; float mp[MAX_N_AXIS];
        get_steps(cs); steps_to_mpos(mp, cs);
        _holdStepsX = cs[X_AXIS];
        _holdStepsZ = (Axes::_numberAxis > Z_AXIS) ? cs[Z_AXIS] : 0;
        _holdMposX = mp[X_AXIS];
        _holdMposZ = (Axes::_numberAxis > Z_AXIS) ? mp[Z_AXIS] : 0.0f;
        _holdWposX = mp[X_AXIS] - curWco(X_AXIS);
        _holdWposZ = (Axes::_numberAxis > Z_AXIS) ? (mp[Z_AXIS] - curWco(Z_AXIS)) : 0.0f;
    }
    void poll() override {
#if defined(ESP32)
        if (_forceWcsSync) { _forceWcsSync = false; _refCheckNeeded = false; applyRamWcsToScales(state_is(State::Idle)); }
        if (_nvsSavePending && state_is(State::Idle)) { _nvsSavePending = false; auto ac = gc_state.modal.coord_select; coords[ac]->set(gc_state.coord_system); gc_ngc_changed(ac); }
        if ((!_pcntX && !_pcntZ) || _calibrating || _inLineTrim) return;
        uint32_t now = millis(); if (now - _lastPollMs < 40) return; _lastPollMs = now;
        trackExternalWco(); readCounters(); float curX = getScaleMmX(), curZ = getScaleMmZ();
        if (state_is(State::Cycle) || state_is(State::Jog)) {
            _wasMoving = true; _manualDirty = false; _accumManualX = _accumManualZ = 0.0f; _idleSettleStartMs = 0;
            _holdCaptured = false; _holdCorrX = 0.0f;
            _prevScaleX = curX; _prevScaleZ = curZ;
        } else if (state_is(State::Idle)) {
            if (_wasMoving) {
                if (_idleSettleStartMs == 0) _idleSettleStartMs = now;
                else if (now - _idleSettleStartMs >= 200) { _wasMoving = false; _prevScaleX = curX; _prevScaleZ = curZ; if (_trimDirty && _persistTrim) saveTrimNvs(); }
            } else {
                float dmx = curX - _prevScaleX, dmz = curZ - _prevScaleZ;
                if (std::fabs(dmx) > 0.035f || std::fabs(dmz) > 0.035f) {
                    if (dmx > 0.035f) _lastDirX = 1; else if (dmx < -0.035f) _lastDirX = -1;
                    if (dmz > 0.035f) _lastDirZ = 1; else if (dmz < -0.035f) _lastDirZ = -1;
                    _accumManualX += dmx; _accumManualZ += dmz; _prevScaleX = curX; _prevScaleZ = curZ; _manualMoveMs = now; _manualDirty = true;
                } else if (_manualDirty && (now - _manualMoveMs >= 250)) {
                    _manualDirty = false; applyManualDeltaToMotors(_accumManualX, _accumManualZ); _accumManualX = _accumManualZ = 0.0f; syncActiveWcsToScales();
                } else if (_zeroSyncPending && (now - _manualMoveMs >= 150)) {
                    _zeroSyncPending = false; syncActiveWcsToScales();
                }
            }
        } else if (state_is(State::Hold)) {
            if (!_holdCaptured && !sys.step_control.executeHold) {
                captureHoldState(curX, curZ);
            }
            _prevScaleX = curX; _prevScaleZ = curZ;
        } else {
            if (state_is(State::Alarm)) { _holdCaptured = false; _holdCorrX = 0.0f; }
            _prevScaleX = curX; _prevScaleZ = curZ;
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
    float _startScaleX = 0.0f, _startScaleZ = 0.0f, _startMposX = 0.0f, _startMposZ = 0.0f, _startPreloadX = 0.0f, _startPreloadZ = 0.0f;
    int8_t _cmdDirX = 0, _cmdDirZ = 0;
    bool _startRevX = false, _startRevZ = false, _startActive = false;

    bool shouldSettleMove(Motion m, AxisMask axisWords, bool& hasX, bool& hasZ) const {
        hasX = _pcntX && ((axisWords & (1 << X_AXIS)) != 0);
        hasZ = _pcntZ && (Axes::_numberAxis > Z_AXIS) && ((axisWords & (1 << Z_AXIS)) != 0);
        int axCnt = (hasX ? 1 : 0) + (hasZ ? 1 : 0);
        if (axCnt == 0 || _settleMode == 3) return false;
        if (_settleMode == 1 && m == Motion::Seek) return false;
        if (_settleMode == 2 && (m != Motion::Linear || axCnt != 1)) return false;
        return true;
    }

    plan_line_data_t makeAuxPlanData(float feed) const {
        plan_line_data_t pl = {};
        pl.feed_rate = feed;
        pl.spindle = gc_state.modal.spindle;
        pl.spindle_speed = gc_state.spindle_speed;
        pl.coolant = gc_state.modal.coolant;
        return pl;
    }

    void recordJogDir(const float* startMpos, const float* targetMpos, AxisMask axisWords) {
        if (_pcntX && (axisWords & (1 << X_AXIS))) {
            float dx = targetMpos[X_AXIS] - startMpos[X_AXIS];
            if (std::fabs(dx) > _xRes) _lastDirX = (dx > 0.0f) ? 1 : -1;
        }
        if (_pcntZ && Axes::_numberAxis > Z_AXIS && (axisWords & (1 << Z_AXIS))) {
            float dz = targetMpos[Z_AXIS] - startMpos[Z_AXIS];
            if (std::fabs(dz) > _zRes) _lastDirZ = (dz > 0.0f) ? 1 : -1;
        }
    }

    void onLineStart(const float* startMpos, const float* targetMpos, AxisMask axisWords, uint8_t motionMode) {
#if defined(ESP32)
        _startRevX = _startRevZ = _startActive = false;
        _startPreloadX = _startPreloadZ = 0.0f;
        _cmdDirX = _cmdDirZ = 0;
        if (_calibrating || _inLineTrim || (!_pcntX && !_pcntZ)) return;

        Motion m = static_cast<Motion>(motionMode);
        float dx = (_pcntX && (axisWords & (1 << X_AXIS))) ? (targetMpos[X_AXIS] - startMpos[X_AXIS]) : 0.0f;
        float dz = (_pcntZ && Axes::_numberAxis > Z_AXIS && (axisWords & (1 << Z_AXIS))) ? (targetMpos[Z_AXIS] - startMpos[Z_AXIS]) : 0.0f;
        if (std::fabs(dx) > _xRes) _cmdDirX = (dx > 0.0f) ? 1 : -1;
        if (std::fabs(dz) > _zRes) _cmdDirZ = (dz > 0.0f) ? 1 : -1;

        bool hasX = false, hasZ = false;
        if (!shouldSettleMove(m, axisWords, hasX, hasZ)) {
            if (_cmdDirX != 0) _lastDirX = _cmdDirX;
            if (_cmdDirZ != 0) _lastDirZ = _cmdDirZ;
            return;
        }

        protocol_buffer_synchronize();
        if (sys.abort()) { _refCheckNeeded = true; return; }
        readCounters();
        _startScaleX = getScaleMmX();
        _startScaleZ = getScaleMmZ();
        _startMposX = startMpos[X_AXIS];
        _startMposZ = (Axes::_numberAxis > Z_AXIS) ? startMpos[Z_AXIS] : 0.0f;
        _startActive = true;

        _inLineTrim = true;
        auto preloadAxis = [&](uint8_t ax, float sMpos, int8_t dir, float tRev, int8_t lDir, bool& outRev, float& outPreload) {
            if (dir == 0) return;
            bool isRev = (lDir != 0 && dir != lDir);
            outRev = isRev;
            if (!isRev || tRev <= 0.001f || _preloadFactor <= 0.01f) return;
            float takeUp = dir * (_preloadFactor * tRev);
            outPreload = std::fabs(takeUp);
            plan_line_data_t pl = makeAuxPlanData(_preloadFeed);
            float p[MAX_N_AXIS], t[MAX_N_AXIS]; steps_t c[MAX_N_AXIS];
            get_steps(c); steps_to_mpos(p, c); memcpy(t, p, sizeof(p)); t[ax] += takeUp;
            mc_linear(t, &pl, p);
            protocol_buffer_synchronize();
            if (sys.abort()) return;
            set_steps(static_cast<axis_t>(ax), motor_pos_to_steps(sMpos, static_cast<axis_t>(ax)));
            plan_sync_position(); gc_sync_position();
        };
        if (hasX) preloadAxis(X_AXIS, startMpos[X_AXIS], _cmdDirX, _trimRevDirX, _lastDirX, _startRevX, _startPreloadX);
        if (hasZ && !sys.abort()) preloadAxis(Z_AXIS, startMpos[Z_AXIS], _cmdDirZ, _trimRevDirZ, _lastDirZ, _startRevZ, _startPreloadZ);
        _inLineTrim = false;
        if (sys.abort()) { _refCheckNeeded = true; _startActive = false; }
#endif
    }
    void onLineEnd(const float* targetMpos, AxisMask axisWords, uint8_t motionMode) {
#if defined(ESP32)
        if (sys.abort()) { _refCheckNeeded = true; _startActive = false; return; }
        if (_calibrating || _inLineTrim || (!_pcntX && !_pcntZ)) return;

        Motion m = static_cast<Motion>(motionMode);
        bool hasX = false, hasZ = false;
        if (!shouldSettleMove(m, axisWords, hasX, hasZ)) {
            if (_cmdDirX != 0) _lastDirX = _cmdDirX;
            if (_cmdDirZ != 0) _lastDirZ = _cmdDirZ;
            _startActive = false;
            return;
        }

        protocol_buffer_synchronize();
        if (sys.abort()) { _refCheckNeeded = true; _startActive = false; return; }

        _inLineTrim = true;
        float wcoX = curWco(X_AXIS);
        float wcoZ = (Axes::_numberAxis > Z_AXIS) ? curWco(Z_AXIS) : 0.0f;
        float tgtWposX = targetMpos[X_AXIS] - wcoX;
        float tgtWposZ = (Axes::_numberAxis > Z_AXIS) ? (targetMpos[Z_AXIS] - wcoZ) : 0.0f;

        int8_t dirX = _cmdDirX;
        int8_t dirZ = _cmdDirZ;
        bool isRevX = _startRevX || (_lastDirX != 0 && dirX != 0 && dirX != _lastDirX);
        bool isRevZ = _startRevZ || (_lastDirZ != 0 && dirZ != 0 && dirZ != _lastDirZ);

        float totalMX = 0.0f, totalMZ = 0.0f;
        uint32_t t0 = millis();
        if (m == Motion::Linear && hasX && hasZ) {
            float trimFeed = std::min(_xApproachFeed, _zApproachFeed);
            for (int iter = 0; iter < _settleIters && (millis() - t0) < 2000; iter++) {
                readCounters();
                float errX = tgtWposX - getScaleMmX();
                float errZ = tgtWposZ - getScaleMmZ();
                bool doneX = (dirX == 0 || std::fabs(errX) <= _xRes || std::fabs(errX) > 2.0f || (errX > 0.0f ? 1 : -1) != dirX);
                bool doneZ = (dirZ == 0 || std::fabs(errZ) <= _zRes || std::fabs(errZ) > 2.0f || (errZ > 0.0f ? 1 : -1) != dirZ);
                if (doneX && doneZ) break;
                float moveX = doneX ? 0.0f : (0.75f * errX);
                float moveZ = doneZ ? 0.0f : (0.75f * errZ);
                totalMX += moveX; totalMZ += moveZ;
                plan_line_data_t pl = makeAuxPlanData(trimFeed);
                float p[MAX_N_AXIS], t[MAX_N_AXIS]; steps_t c[MAX_N_AXIS];
                get_steps(c); steps_to_mpos(p, c); memcpy(t, p, sizeof(p));
                t[X_AXIS] += moveX; t[Z_AXIS] += moveZ;
                mc_linear(t, &pl, p);
                protocol_buffer_synchronize();
                if (sys.abort()) break;
                delay(20);
            }
        } else {
            auto trimAxis = [&](uint8_t ax, float tgtWpos, float res, float appFeed, int8_t dir, float& totalM, auto getScaleFn) {
                if (dir == 0) return;
                for (int iter = 0; iter < _settleIters && (millis() - t0) < 2000; iter++) {
                    readCounters();
                    float err = tgtWpos - getScaleFn();
                    if (std::fabs(err) <= res || std::fabs(err) > 2.0f) break;
                    if ((err > 0.0f ? 1 : -1) != dir) break;
                    float move = 0.75f * err; totalM += move;
                    plan_line_data_t pl = makeAuxPlanData(appFeed);
                    float p[MAX_N_AXIS], t[MAX_N_AXIS]; steps_t c[MAX_N_AXIS];
                    get_steps(c); steps_to_mpos(p, c); memcpy(t, p, sizeof(p)); t[ax] += move;
                    mc_linear(t, &pl, p);
                    protocol_buffer_synchronize();
                    if (sys.abort()) break;
                    delay(20);
                }
            };
            if (hasX) trimAxis(X_AXIS, tgtWposX, _xRes, _xApproachFeed, dirX, totalMX, [&]() { return getScaleMmX(); });
            if (hasZ && !sys.abort()) trimAxis(Z_AXIS, tgtWposZ, _zRes, _zApproachFeed, dirZ, totalMZ, [&]() { return getScaleMmZ(); });
        }

        if (sys.abort()) {
            _inLineTrim = false;
            _refCheckNeeded = true;
            _startActive = false;
            return;
        }

        readCounters();
        if (hasX) {
            if (_startActive) {
                float cmdMoveX = std::fabs(targetMpos[X_AXIS] - _startMposX);
                float scaleMoveX = std::fabs(getScaleMmX() - _startScaleX);
                float motorTravelX = cmdMoveX + _startPreloadX + std::fabs(totalMX);
                float slackX = std::max(0.0f, std::min(1.5f, motorTravelX - scaleMoveX));
                if (isRevX && cmdMoveX > _xRes && slackX > 0.001f) {
                    _trimRevDirX = (_trimRevDirX <= 0.001f) ? slackX : (0.7f * _trimRevDirX + 0.3f * slackX);
                    _trimDirty = true;
                }
            }
            if (dirX != 0) _lastDirX = dirX;
            set_steps(X_AXIS, motor_pos_to_steps(targetMpos[X_AXIS], X_AXIS));
        }
        if (hasZ) {
            if (_startActive) {
                float cmdMoveZ = std::fabs(targetMpos[Z_AXIS] - _startMposZ);
                float scaleMoveZ = std::fabs(getScaleMmZ() - _startScaleZ);
                float motorTravelZ = cmdMoveZ + _startPreloadZ + std::fabs(totalMZ);
                float slackZ = std::max(0.0f, std::min(1.5f, motorTravelZ - scaleMoveZ));
                if (isRevZ && cmdMoveZ > _zRes && slackZ > 0.001f) {
                    _trimRevDirZ = (_trimRevDirZ <= 0.001f) ? slackZ : (0.7f * _trimRevDirZ + 0.3f * slackZ);
                    _trimDirty = true;
                }
            }
            if (dirZ != 0) _lastDirZ = dirZ;
            set_steps(Z_AXIS, motor_pos_to_steps(targetMpos[Z_AXIS], Z_AXIS));
        }
        _startActive = false;
        plan_sync_position(); gc_sync_position(); _inLineTrim = false; readCounters(); _prevScaleX = getScaleMmX(); _prevScaleZ = getScaleMmZ();
#endif
    }    Error setApproachFeedCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) { float f = atof(v); if (f >= 5.0f && f <= 1000.0f) { _xApproachFeed = _zApproachFeed = f; saveTrimNvs(); } }
        log_info_to(o, "DRO approach_feed = F" << String(_xApproachFeed, 1).c_str()); return Error::Ok;
    }
    Error resetTrimCmd(const char*, AuthenticationLevel, Channel& o) {
        _trimSameDirX = _trimRevDirX = _trimSameDirZ = _trimRevDirZ = 0.0f; saveTrimNvs();
        log_info_to(o, "DRO adaptive trims reset to 0"); return Error::Ok;
    }
    Error setCalibratingCmd(const char* v, AuthenticationLevel, Channel&) { _calibrating = (v && atoi(v) != 0); return Error::Ok; }
    Error setHoldCorrCmd(const char* v, AuthenticationLevel, Channel& o) {
#if defined(ESP32)
        if (v && *v) {
            float c = atof(v);
            if (std::fabs(c) > 10.0f) return Error::InvalidValue;
            readCounters();
            if (!_holdCaptured) {
                captureHoldState(getScaleMmX(), getScaleMmZ());
            }
            _holdCorrX = c;
        }
        log_info_to(o, "DRO hold_corr_x = " << String(_holdCorrX, 4).c_str());
#endif
        return Error::Ok;
    }

    Error holdReturnCmd(const char*, AuthenticationLevel, Channel& o) {
#if defined(ESP32)
        if (!_holdCaptured || (!_pcntX && !_pcntZ)) {
            _holdCaptured = false;
            _holdCorrX = 0.0f;
            return Error::Ok;
        }
        _holdCaptured = false;
        readCounters();
        float curX = getScaleMmX();
        float curZ = getScaleMmZ();
        float targetX = _holdScaleX + _holdCorrX;
        float targetZ = _holdScaleZ;
        float dx = targetX - curX;
        float dz = targetZ - curZ;
        bool needMoveX = (_pcntX && std::fabs(dx) > _xRes);
        bool needMoveZ = (_pcntZ && Axes::_numberAxis > Z_AXIS && std::fabs(dz) > _zRes);

        if (needMoveX || needMoveZ) {
            protocol_cancel_disable_steppers();
            Machine::Axes::set_disable(false, false);
            delay(50);

            if (plan_get_current_block() == nullptr) {
                auto savedSuspend = sys.suspend();
                State savedState = sys.state();
                auto zeroSus = savedSuspend;
                zeroSus.value = 0;
                sys.set_suspend(zeroSus);
                sys.step_control = {};
                set_state(State::Cycle);

                _inLineTrim = true;
                auto moveAxisClosedLoop = [&](uint8_t ax, float tgtScale, float feed) {
                    float res = (ax == X_AXIS) ? _xRes : _zRes;
                    for (int pass = 0; pass < 4 && !sys.abort(); ++pass) {
                        readCounters();
                        float cur = (ax == X_AXIS) ? getScaleMmX() : getScaleMmZ();
                        float err = tgtScale - cur;
                        if (std::fabs(err) <= res || std::fabs(err) > 80.0f) break;
                        plan_line_data_t pl = makeAuxPlanData((pass == 0) ? feed : std::min(feed, (ax == X_AXIS) ? _xApproachFeed : _zApproachFeed));
                        float p[MAX_N_AXIS], t[MAX_N_AXIS];
                        steps_t c[MAX_N_AXIS];
                        get_steps(c);
                        steps_to_mpos(p, c);
                        memcpy(t, p, sizeof(p));
                        t[ax] += err;
                        mc_linear(t, &pl, p);
                        protocol_buffer_synchronize();
                        delay(20);
                    }
                };

                float feedX = std::max(_xApproachFeed, std::min(gc_state.feed_rate > 0.0f ? gc_state.feed_rate : 200.0f, 300.0f));
                float feedZ = std::max(_zApproachFeed, std::min(gc_state.feed_rate > 0.0f ? gc_state.feed_rate : 200.0f, 300.0f));

                if (dx < 0.0f) {
                    if (needMoveZ) moveAxisClosedLoop(Z_AXIS, targetZ, feedZ);
                    if (needMoveX && !sys.abort()) moveAxisClosedLoop(X_AXIS, targetX, feedX);
                } else {
                    if (needMoveX) moveAxisClosedLoop(X_AXIS, targetX, feedX);
                    if (needMoveZ && !sys.abort()) moveAxisClosedLoop(Z_AXIS, targetZ, feedZ);
                }
                _inLineTrim = false;

                sys.set_suspend(savedSuspend);
                set_state(savedState);
            }
        }

        if (!sys.abort()) {
            _holdCorrX = 0.0f;
            readCounters();
            if (_pcntX) {
                _zeroTicksX = _accTicksX - (int64_t)llroundf(_holdWposX / _xRes);
                set_steps(X_AXIS, _holdStepsX);
                gc_state.position[X_AXIS] = _holdMposX;
            }
            if (_pcntZ && Axes::_numberAxis > Z_AXIS) {
                _zeroTicksZ = _accTicksZ - (int64_t)llroundf(_holdWposZ / _zRes);
                set_steps(Z_AXIS, _holdStepsZ);
                gc_state.position[Z_AXIS] = _holdMposZ;
            }
            plan_sync_position();
            _prevScaleX = getScaleMmX();
            _prevScaleZ = getScaleMmZ();
        }
        log_info_to(o, "DRO hold_return done");
#endif
        return Error::Ok;
    }
    Error zeroScalesCmd(const char* v, AuthenticationLevel, Channel& o) {
        readCounters(); float tx = 0.0f, tz = 0.0f; bool sx = false, sz = false;
        if (!v || !*v || strcasecmp(v, "ALL") == 0) { sx = sz = true; }
        else if (v[0] == 'X' || v[0] == 'x') { sx = true; if (v[1] == '=') tx = atof(v + 2); }
        else if (v[0] == 'Z' || v[0] == 'z') { sz = true; if (v[1] == '=') tz = atof(v + 2); }
        else return Error::InvalidValue;
                if (sx) { _zeroTicksX = _accTicksX - (int64_t)llroundf(tx / _xRes); _lastWcoX = curWco(X_AXIS); }
        if (sz) { _zeroTicksZ = _accTicksZ - (int64_t)llroundf(tz / _zRes); if (Axes::_numberAxis > Z_AXIS) _lastWcoZ = curWco(Z_AXIS); }
        _prevScaleX = getScaleMmX(); _prevScaleZ = getScaleMmZ(); _accumManualX = _accumManualZ = 0.0f; _manualDirty = false; _zeroSyncPending = false; _forceWcsSync = false; _refCheckNeeded = false;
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
    Error setPreloadFeedCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) {
            float f = atof(v);
            if (f < 10.0f || f > 2000.0f) return Error::InvalidValue;
            _preloadFeed = f;
            saveTrimNvs();
        }
        log_info_to(o, "DRO preload_feed = F" << String(_preloadFeed, 0).c_str()); return Error::Ok;
    }
    Error setSettleItersCmd(const char* v, AuthenticationLevel, Channel& o) {
        if (v && *v) {
            int n = atoi(v);
            if (n < 1 || n > 5) return Error::InvalidValue;
            _settleIters = static_cast<uint8_t>(n);
            saveTrimNvs();
        }
        log_info_to(o, "DRO settle_iters = " << (int)_settleIters); return Error::Ok;
    }
    Error reportDroStatus(const char*, AuthenticationLevel, Channel& o) {
        readCounters(); log_info_to(o, "DRO X=" << String(getScaleMmX(), 3).c_str() << " (" << String(_trimSameDirX, 3).c_str() << "/" << String(_trimRevDirX, 3).c_str()
            << ") F" << String(_xApproachFeed, 0).c_str() << " Z=" << String(getScaleMmZ(), 3).c_str() << " (" << String(_trimSameDirZ, 3).c_str() << "/" << String(_trimRevDirZ, 3).c_str()
            << ") F" << String(_zApproachFeed, 0).c_str() << " Settle=" << settleModeStr() << " Persist=" << (_persistTrim ? "1" : "0") << " Preload=" << String(_preloadFactor, 2).c_str() << (_refCheckNeeded ? " RefCheck=1" : "")); return Error::Ok;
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
static Error cmd_dro_preload_feed(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setPreloadFeedCmd(v, a, o) : Error::Ok; }
static Error cmd_dro_settle_iters(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setSettleItersCmd(v, a, o) : Error::Ok; }
UserCommand dro_cal_flag_cmd(nullptr, "DRO/Calibrating", cmd_set_calibrating, nullptr);
static Error cmd_dro_hold_corr(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->setHoldCorrCmd(v, a, o) : Error::Ok; }
static Error cmd_dro_hold_return(const char* v, AuthenticationLevel a, Channel& o) { return s_dro ? s_dro->holdReturnCmd(v, a, o) : Error::Ok; }
UserCommand dro_zero_cmd(nullptr, "DRO/Zero", cmd_dro_zero, nullptr);
UserCommand dro_hold_corr_cmd(nullptr, "DRO/HoldCorrX", cmd_dro_hold_corr, anyState, WG, false, false);
UserCommand dro_hold_return_cmd(nullptr, "DRO/HoldReturn", cmd_dro_hold_return, anyState, WG, false, false);
UserCommand dro_stat_cmd(nullptr, "DRO/Status", cmd_dro_status, nullptr);
UserCommand dro_feed_cmd(nullptr, "DRO/ApproachFeed", cmd_approach_feed, nullptr);
UserCommand dro_reset_trim_cmd(nullptr, "DRO/ResetTrim", cmd_reset_trim, nullptr);
UserCommand dro_settle_cmd(nullptr, "DRO/Settle", cmd_dro_settle, nullptr);
UserCommand dro_persist_cmd(nullptr, "DRO/Persist", cmd_dro_persist, nullptr);
UserCommand dro_preload_cmd(nullptr, "DRO/Preload", cmd_dro_preload, nullptr);
UserCommand dro_preload_feed_cmd(nullptr, "DRO/PreloadFeed", cmd_dro_preload_feed, nullptr);
UserCommand dro_settle_iters_cmd(nullptr, "DRO/SettleIters", cmd_dro_settle_iters, nullptr);
}
void dro_report_status(LogStream& msg) { if (s_dro) s_dro->status_report_stream(msg); }
void dro_poll() { if (s_dro) s_dro->poll(); }
void dro_on_line_start(const float* startMpos, const float* targetMpos, AxisMask axisWords, uint8_t motionMode) { if (s_dro) s_dro->onLineStart(startMpos, targetMpos, axisWords, motionMode); }
void dro_on_line_end(const float* targetMpos, AxisMask axisWords, uint8_t motionMode) { if (s_dro) s_dro->onLineEnd(targetMpos, axisWords, motionMode); }
void dro_record_jog_dir(const float* startMpos, const float* targetMpos, AxisMask axisWords) { if (s_dro) s_dro->recordJogDir(startMpos, targetMpos, axisWords); }
