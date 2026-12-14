#pragma once
#include <string>
#include <vector>
#include <deque>
#include <map>
#include <stdexcept>
#include <cmath>
#include <cstdio>

namespace bigboi {

// C++20 Port of Moogert/big-boi-laser SafetyState, LegacyLaserProtocol, and Priority-Stop Queue
enum class OutputState { OFF, ON, UNKNOWN };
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

class BwtLaserSafetyController {
public:
    static constexpr size_t kMaxBleChunkBytes = 14;

    explicit BwtLaserSafetyController(bool allowHardware = false)
        : allowHardware_(allowHardware) {}

    LaserSafetyState state() const { return state_; }
    OutputState outputState() const { return output_; }
    const std::vector<std::string>& auditLog() const { return audit_; }

    // Chunk ASCII frame + "\r\n" into <= 14-byte BLE GATT payloads (matching Protocol.kt)
    static std::vector<std::string> chunkBleFrame(const std::string& cmdLine) {
        std::string full = cmdLine + "\r\n";
        std::vector<std::string> out;
        for (size_t i = 0; i < full.size(); i += kMaxBleChunkBytes) {
            out.push_back(full.substr(i, kMaxBleChunkBytes));
        }
        return out;
    }

    // Reassemble fragmented BLE GATT notifications into complete "\r\n"-terminated frames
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
        state_ = LaserSafetyState::Safe;
        output_ = OutputState::OFF;
        logAudit("OK: Identity verified (BWTLASER)");
        return true;
    }

    // Enqueue command — RequestStop ALWAYS preempts the front of the queue and flushes pending config writes!
    bool enqueueCommand(const QueuedBwtTx& cmd, std::string& errOut) {
        if (cmd.kind == BwtCommandKind::RequestStop) {
            // Preemptive Stop Invariant (fixes capstone report semaphore gap):
            // Purge any unexecuted configuration/emission commands and jump straight to front!
            txQueue_.clear();
            txQueue_.push_front(cmd);
            state_ = LaserSafetyState::Stopping;
            logAudit("PRIORITY_STOP: Flushed pending queue, scheduled WEN N at head");
            return true;
        }

        if (state_ != LaserSafetyState::Safe && state_ != LaserSafetyState::ReadyToArm &&
            state_ != LaserSafetyState::Armed && state_ != LaserSafetyState::Emitting) {
            errOut = "REJECTED: Controller not in verified safe/ready state";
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
                    // Conservative 1..99% cap per manufacturer-manual-evidence.md
                    if (v < 1.0 || v > 99.0) { errOut = "duty_cycle_percent out of [1..99]"; return false; }
                } else {
                    errOut = "Parameter not allowlisted: " + k;
                    return false;
                }
            }
        }

        txQueue_.push_back(cmd);
        return true;
    }

    const std::deque<QueuedBwtTx>& pendingQueue() const { return txQueue_; }

    // Simulate communication drop -> MUST preserve uncertainty (OutputState::UNKNOWN), NEVER claim OFF!
    void onCommunicationLost() {
        txQueue_.clear();
        state_ = LaserSafetyState::CommunicationLost;
        output_ = OutputState::UNKNOWN;
        logAudit("FAULT: BLE communication lost -> OutputState=UNKNOWN");
    }

    void confirmStopResponse(const std::string& rxLine) {
        if (rxLine == "REN 0") {
            output_ = OutputState::OFF;
            state_ = LaserSafetyState::Safe;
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
    std::string rxAccumulator_;
    std::deque<QueuedBwtTx> txQueue_;
    std::vector<std::string> audit_;
};

} // namespace bigboi
