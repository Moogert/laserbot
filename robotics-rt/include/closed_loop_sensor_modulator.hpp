#pragma once
#include "trajectory_physics_and_exporter.hpp"
#include <algorithm>
#include <cmath>

namespace bigboi {

// Real-time 1 kHz sensor inputs from coaxial/off-axis Pyrometer + Plasma-Plume Photodiode / Ultrasonic Sensor
struct InPassSensorTelemetry {
    double spotTempC       = 65.0; // Optris CTlaser 1-3ms pyrometer reading (deg C)
    double plumeIntensity  = 0.75; // Normalized [0..1] 400-650nm optical emission / 40kHz acoustic ablation energy
    bool cn8AlarmActive    = false;// RelFar CN8.Pin5 hardware fault
    bool shieldSeatedClosed= true; // DI_SHUTTER_CLOSED (CN6.Pin3/4)
};

// Real-time 1 kHz control outputs to RelFar V4 (CN2 DA+ 0-10V, CN6.2 Start) and UR RTDE (speed_slider_fraction)
struct ClosedLoopCommand {
    bool doLaserGateOn          = false; // CN6.Pin2 (24V digital gate)
    double analogPowerVolts0_10 = 0.0;   // CN2.DA+ (0.0V..10.0V -> 0..100% power modulation)
    double effectivePowerPct    = 0.0;
    double urSpeedSlider        = 1.0;   // SDU ur_rtde speed_slider_fraction [0.55 .. 1.45]
    const char* activeRegime    = "OFF"; // THERMAL_CUTOFF, THERMAL_THROTTLE, HEAVY_PLUME_DWELL, CLEAN_SPEED_BOOST, NOMINAL
};

// Strict 3-Priority Closed-Loop Law:
//   Priority 1 (Safety / Never Burn): Enforce hard substrate thermal ceiling (e.g. 135C on 0.8mm auto sheet)
//   Priority 2 (Cleanliness):         Slow feedrate when plasma-plume emission indicates thick remaining oxide/grease
//   Priority 3 (Speed Optimization):  Boost UR speed_slider up to 1.45x once plume extinguishes & temp has headroom!
class ClosedLoopSensorModulator {
public:
    static double maxSafeTempForRecipe(const RecipeProfile& recipe) {
        if (recipe.id == "auto_sheet_08mm") return 135.0; // Thin car body panel warp/blueing threshold
        if (recipe.id == "cast_degrease")   return 175.0; // Flash-vaporization ceiling for oil/castings
        return 240.0;                                     // Heavy structural steel (>3mm) temper ceiling
    }

    static ClosedLoopCommand compute1kHzStep(
        const RecipeProfile& recipe,
        double nominalPowerPct,
        bool inLaserCruiseWindow,
        bool dryRunRedGuide,
        const InPassSensorTelemetry& sens)
    {
        ClosedLoopCommand cmd{};

        // Hard fail-closed interlocks
        if (dryRunRedGuide || !inLaserCruiseWindow || sens.cn8AlarmActive || !sens.shieldSeatedClosed) {
            cmd.doLaserGateOn        = false;
            cmd.analogPowerVolts0_10 = 0.0;
            cmd.effectivePowerPct    = 0.0;
            cmd.urSpeedSlider        = 1.0;
            cmd.activeRegime         = (!sens.shieldSeatedClosed || sens.cn8AlarmActive) ? "INTERLOCK_STOP" : "NON_EMITTING";
            return cmd;
        }

        const double maxTempC  = maxSafeTempForRecipe(recipe);
        const double warnTempC = maxTempC * 0.80; // Proportional power foldback begins at 80% of ceiling
        const double basePwr   = std::clamp(std::min(nominalPowerPct, recipe.maxPowerPct), 0.0, 100.0);

        // PRIORITY 1: Never burn, warp, or temper-blue the substrate!
        if (sens.spotTempC >= maxTempC) {
            cmd.doLaserGateOn        = false; // Instant microsecond CN6.2 gate drop!
            cmd.analogPowerVolts0_10 = 0.0;
            cmd.effectivePowerPct    = 0.0;
            cmd.urSpeedSlider        = 1.25;  // Keep moving past hot spot while beam is gated off
            cmd.activeRegime         = "THERMAL_CUTOFF";
            return cmd;
        }

        cmd.doLaserGateOn = true;
        double powerScale = 1.0;
        if (sens.spotTempC > warnTempC) {
            // Smooth linear foldback from 100% -> 35% of basePwr as spot approaches maxTempC
            double frac = (sens.spotTempC - warnTempC) / std::max(1.0, maxTempC - warnTempC);
            powerScale = std::clamp(1.0 - 0.65 * frac, 0.35, 1.0);
            cmd.effectivePowerPct    = basePwr * powerScale;
            cmd.analogPowerVolts0_10 = cmd.effectivePowerPct * 0.10;
            cmd.urSpeedSlider        = 1.18; // Accelerate slightly to shed local heat input (J/mm^2)
            cmd.activeRegime         = "THERMAL_THROTTLE";
            return cmd;
        }

        cmd.effectivePowerPct    = basePwr;
        cmd.analogPowerVolts0_10 = basePwr * 0.10;

        // PRIORITY 2: Guarantee cleanliness when thick rust/grease plume is actively ablating
        double plume = std::clamp(sens.plumeIntensity, 0.0, 1.0);
        if (plume >= 0.65) {
            // Dense bright ablation plume -> slow TCP down (down to 0.62x) so pass clears heavy scale in 1 shot
            cmd.urSpeedSlider = std::clamp(1.0 - 0.38 * ((plume - 0.65) / 0.35), 0.62, 1.0);
            cmd.activeRegime  = "HEAVY_PLUME_DWELL";
            return cmd;
        }

        // PRIORITY 3: Optimize cycle speed! Plume has extinguished (< 0.18 = bare metal reflective state)
        // AND substrate temperature is comfortably cool -> ramp speed up to 1.45x!
        if (plume <= 0.18 && sens.spotTempC <= warnTempC * 0.85) {
            double boost = 1.0 + 0.45 * ((0.18 - plume) / 0.18);
            cmd.urSpeedSlider = std::clamp(boost, 1.0, 1.45);
            cmd.activeRegime  = "CLEAN_SPEED_BOOST";
            return cmd;
        }

        cmd.urSpeedSlider = 1.0;
        cmd.activeRegime  = "NOMINAL";
        return cmd;
    }
};

} // namespace bigboi
