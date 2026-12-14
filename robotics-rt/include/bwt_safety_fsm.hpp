#pragma once
#include <string>
#include <vector>
#include <deque>
#include <map>
#include <stdexcept>
#include <cmath>
#include <cstdio>

namespace bigboi {

enum class OutputState { OFF, ON, UNKNOWN };
enum class ScannerShutterState { ConfirmedClosed, OpenForScan, FaultUnconfirmed };

enum class LaserSafetyState {
    Disconnected,
    Connecting,
    ConnectedUnverified,
    Safe,
    ConfigurationPending,
    ReadyToArm,
    Armed,
    EmissionRequested,
    Emitting,
    Stopping,
    Fault,
    InterlockOpen,
    CommunicationLost
};

enum class BwtCommandKind {
    Identify,
    ReadStatus,
    ApplyParameters,
    SelectWaveform,
    RequestEmission,
    RequestStop
};

struct QueuedBwtTx {
    BwtCommandKind kind;
    std::map<std::string, double> params;
    int waveformSlot = 0;
};

// Fail-Closed Laser + Spring-Return MIRACO Blast-Shutter Hardware Interlock FSM
// Mirrors hardwired RelFar V4 CN6.Pin3/4 (DI_SHUTTER_CLOSED limit switch in series) & CN8.Pin3 (Processing lockout)
class BwtLaserSafetyController {
public:
    static constexpr size_t kMaxBleChunkBytes = 14;

    explicit BwtLaserSafetyController(bool allowHardware = false)
        : allowHardware_(allowHardware) {}

    LaserSafetyState state() const { return state_; }
    OutputState outputState() const { return output_; }
    const std::vector<std::string>& auditLog() const { return audit_; }

    bool shutterValveEnergized() const { return doShutterValveOpen_; }
    bool shutterClosedSwitchConfirmed() const { return diShutterClosedSwitch_; }
    bool isShutterSafeForLaser() const { return !doShutterValveOpen_ && diShutterClosedSwitch_; }

    ScannerShutterState shutterState() const {
        if (doShutterValveOpen_) return ScannerShutterState::OpenForScan;
        if (diShutterClosedSwitch_) return ScannerShutterState::ConfirmedClosed;
        return ScannerShutterState::FaultUnconfirmed;
    }

    const char* shutterStateName() const {
        switch (shutterState()) {
            case ScannerShutterState::ConfirmedClosed:  return "CLOSED_LOCKED";
            case ScannerShutterState::OpenForScan:      return "OPEN_SCANNING";
            case ScannerShutterState::FaultUnconfirmed: return "FAULT_UNSEATED";
            default:                                    return "FAULT_UNSEATED";
        }
    }

    // Open spring-return blast shield ONLY when laser is verified OFF and CN8.Pin3 (Processing) is inactive!
    bool requestOpenShutter(std::string& errOut) {
        if (output_ != OutputState::OFF || diCn8ProcessingActive_) {
            errOut = "REJECTED: Cannot open MIRACO shield while laser output != OFF or CN8.3 Processing active";
            logAudit("SHUTTER_DENIED: Laser not verified OFF");
            return false;
        }
        doShutterValveOpen_    = true;
        diShutterClosedSwitch_ = false; // Limit switch opens immediately as visor lifts off seat -> breaks CN6.3/4!
        state_ = LaserSafetyState::InterlockOpen;
        logAudit("SHUTTER_OPEN: DO_SCAN_SHUTTER=24V (CN6.3/4 hardware interlock OPEN)");
        return true;
    }

    // De-energize 24V valve (spring snaps visor shut) and verify physical closed-seat limit switch (DI_SHUTTER_CLOSED)
    bool releaseAndConfirmShutterClosed(bool limitSwitchSeated = true) {
        doShutterValveOpen_    = false;
        diShutterClosedSwitch_ = limitSwitchSeated;
        if (limitSwitchSeated) {
            if (output_ == OutputState::OFF && state_ == LaserSafetyState::InterlockOpen) {
                state_ = LaserSafetyState::Safe;
            }
            logAudit("SHUTTER_CLOSED: DO_SCAN_SHUTTER=0V, DI_SHUTTER_CLOSED=HIGH (CN6.3/4 re-armed)");
            return true;
        } else {
            state_ = LaserSafetyState::InterlockOpen;
            logAudit("FAULT: Shutter closed switch NOT seated (DI_SHUTTER_CLOSED=LOW -> CN6.3/4 LOCKED)");
            return false;
        }
    }

    void setCn8ProcessingFeedback(bool active) {
        diCn8ProcessingActive_ = active;
        if (active) output_ = OutputState::ON;
    }

    static std::vector<std::string> chunkBleFrame(const std::string& cmdLine) {
        std::string full = cmdLine + "\r\n";
        std::vector<std::string> out;
        for (size_t i = 0; i < full.size(); i += kMaxBleChunkBytes) {
            out.push_back(full.substr(i, kMaxBleChunkBytes));
        }
        return out;
    }

    std::vector<std::string> feedBleRxFragment(const std::string& chunk) {
        rxAccumulator_ += chunk;
        std::vector<std::string> completeLines;
        for (;;) {
            size_t pos = rxAccumulator_.find("\r\n");
            if (pos == std::string::npos) break;
            completeLines.push_back(rxAccumulator_.substr(0, pos));
            rxAccumulator_.erase(0, pos + 2);
        }
        return completeLines;
    }

    bool connectAndVerifyIdentity(const std::string& rxBanner) {
        state_ = LaserSafetyState::Connecting;
        logAudit("TX: RBWT");
        if (rxBanner != "BWTLASER") {
            state_ = LaserSafetyState::ConnectedUnverified;
            output_ = OutputState::UNKNOWN;
            logAudit("REJECT: Identity banner mismatch (" + rxBanner + ")");
            return false;
        }
        state_ = isShutterSafeForLaser() ? LaserSafetyState::Safe : LaserSafetyState::InterlockOpen;
        output_ = OutputState::OFF;
        logAudit("OK: Identity verified (BWTLASER), Shield=" + std::string(shutterStateName()));
        return true;
    }

    bool enqueueCommand(const QueuedBwtTx& cmd, std::string& errOut) {
        if (cmd.kind == BwtCommandKind::RequestStop) {
            txQueue_.clear();
            txQueue_.push_front(cmd);
            // Fail-closed: E-STOP also drops 24V shutter valve so return spring protects MIRACO optics!
            doShutterValveOpen_ = false;
            diCn8ProcessingActive_ = false;
            state_ = LaserSafetyState::Stopping;
            logAudit("PRIORITY_STOP: Flushed queue, WEN N at head, DO_SCAN_SHUTTER=0V (spring-close)");
            return true;
        }

        if (cmd.kind == BwtCommandKind::RequestEmission) {
            if (!isShutterSafeForLaser()) {
                errOut = "REJECTED: MIRACO blast shield not confirmed CLOSED (DI_SHUTTER_CLOSED=LOW / CN6 open)";
                logAudit("INTERLOCK_BLOCK: Emission denied -> MIRACO shield not seated CLOSED");
                return false;
            }
        }

        if (state_ != LaserSafetyState::Safe && state_ != LaserSafetyState::ReadyToArm &&
            state_ != LaserSafetyState::Armed && state_ != LaserSafetyState::Emitting) {
            errOut = "REJECTED: Controller not in verified safe/ready state (Interlock/Shield open or fault)";
            return false;
        }

        if (cmd.kind == BwtCommandKind::SelectWaveform) {
            if (output_ != OutputState::OFF) {
                errOut = "REJECTED: Waveform changes prohibited while output is ON or UNKNOWN";
                return false;
            }
            if (cmd.waveformSlot < 0 || cmd.waveformSlot > 8) {
                errOut = "REJECTED: Waveform slot outside [0..8]";
                return false;
            }
        }

        if (cmd.kind == BwtCommandKind::ApplyParameters) {
            if (output_ != OutputState::OFF) {
                errOut = "REJECTED: Live parameter changes during emission are fail-closed";
                return false;
            }
            for (const auto& [k, v] : cmd.params) {
                if (k == "output_percent") {
                    if (v < 0.0 || v > 100.0) { errOut = "output_percent out of [0..100]"; return false; }
                } else if (k == "pwm_frequency_hz") {
                    if (v < 1.0 || v > 5000.0) { errOut = "pwm_frequency_hz out of [1..5000]"; return false; }
                } else if (k == "duty_cycle_percent") {
                    if (v < 1.0 || v > 99.0) { errOut = "duty_cycle_percent out of [1..99]"; return false; }
                } else {
                    errOut = "Parameter not allowlisted: " + k;
                    return false;
                }
            }
        }

        if (cmd.kind == BwtCommandKind::RequestEmission) {
            output_ = OutputState::ON;
            diCn8ProcessingActive_ = true;
            state_ = LaserSafetyState::Emitting;
            logAudit("EMISSION_ARMED: Shield confirmed CLOSED, CN6.2 Start gated ON");
        }

        txQueue_.push_back(cmd);
        return true;
    }

    const std::deque<QueuedBwtTx>& pendingQueue() const { return txQueue_; }

    void onCommunicationLost() {
        txQueue_.clear();
        doShutterValveOpen_ = false; // Spring-close blast shield immediately on comm loss!
        state_ = LaserSafetyState::CommunicationLost;
        output_ = OutputState::UNKNOWN;
        logAudit("FAULT: Communication lost -> OutputState=UNKNOWN, DO_SCAN_SHUTTER=0V");
    }

    void confirmStopResponse(const std::string& rxLine) {
        if (rxLine == "REN 0") {
            output_ = OutputState::OFF;
            diCn8ProcessingActive_ = false;
            state_ = isShutterSafeForLaser() ? LaserSafetyState::Safe : LaserSafetyState::InterlockOpen;
            logAudit("OK: Stop confirmed via REN 0");
        } else {
            output_ = OutputState::UNKNOWN;
            state_ = LaserSafetyState::Fault;
            logAudit("FAULT: Stop unconfirmed (" + rxLine + ") -> OutputState=UNKNOWN");
        }
    }

private:
    void logAudit(const std::string& msg) { audit_.push_back(msg); }

    bool allowHardware_ = false;
    LaserSafetyState state_ = LaserSafetyState::Disconnected;
    OutputState output_ = OutputState::UNKNOWN;
    bool doShutterValveOpen_    = false; // 0V = spring-closed by default
    bool diShutterClosedSwitch_ = true;  // Physical reed/microswitch seated closed on startup
    bool diCn8ProcessingActive_ = false; // RelFar CN8.Pin3 (0V active-low Processing feedback)
    std::string rxAccumulator_;
    std::deque<QueuedBwtTx> txQueue_;
    std::vector<std::string> audit_;
};

} // namespace bigboi
