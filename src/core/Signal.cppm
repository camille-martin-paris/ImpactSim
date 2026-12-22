// SPDX-License-Identifier: Apache-2.0
// Signal processing of crash-test channels: the channel frequency classes of SAE J211-1 and the injury criteria computed
// from filtered accelerations.
export module impactsim.core:signal;

import std;

export namespace impactsim {

/// Channel frequency classes of SAE J211-1 used here.
enum class ChannelClass : int { cfc60 = 60, cfc180 = 180, cfc600 = 600, cfc1000 = 1000 };

/// Filters `samples`, taken every `period` seconds, with the phaseless four-pole Butterworth filter of SAE J211-1:
/// a two-pole filter run forwards, then backwards.
std::vector<double> filterChannel(std::span<const double> samples, double period, ChannelClass channelClass);

/// Head injury criterion over windows of at most `window` seconds (0.015 for HIC15). `acceleration` is the resultant in g,
/// sampled every `period` seconds. Returns the criterion and the bounds of the window that gives it.
struct HeadInjury {
    double value = 0;
    double start = 0;
    double end = 0;
};
HeadInjury headInjuryCriterion(std::span<const double> acceleration, double period, double window = 0.015);

/// The highest level that the signal exceeds continuously for `duration` seconds (the "3 ms clip" of chest acceleration).
double sustainedLevel(std::span<const double> samples, double period, double duration = 0.003);

/// Probability of an AIS 3+ head injury for a HIC15 value (NHTSA risk curve, a log-normal law).
double headInjuryRisk(double hic15);

}  // namespace impactsim
