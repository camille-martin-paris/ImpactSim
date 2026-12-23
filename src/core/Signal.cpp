// SPDX-License-Identifier: Apache-2.0
module impactsim.core;

import std;

namespace impactsim {

std::vector<double> filterChannel(std::span<const double> samples, double period, ChannelClass channelClass) {
    std::vector<double> output(samples.begin(), samples.end());
    if (samples.size() < 3 || period <= 0)
        return output;
    // SAE J211-1, appendix C.
    const double wd = 2.0 * std::numbers::pi * static_cast<double>(std::to_underlying(channelClass)) * 2.0775;
    const double wa = std::tan(wd * period / 2.0);
    const double root2 = std::numbers::sqrt2;
    const double denominator = 1.0 + root2 * wa + wa * wa;
    const double a0 = wa * wa / denominator;
    const double a1 = 2.0 * a0;
    const double a2 = a0;
    const double b1 = -2.0 * (wa * wa - 1.0) / denominator;
    const double b2 = (-1.0 + root2 * wa - wa * wa) / denominator;

    const auto pass = [&](auto first, auto last) {
        // Started as if the signal had always held its first value, so that an offset causes no transient.
        double x1 = *first, x2 = *first, y1 = *first, y2 = *first;
        for (auto it = first; it != last; ++it) {
            const double x0 = *it;
            const double y0 = a0 * x0 + a1 * x1 + a2 * x2 + b1 * y1 + b2 * y2;
            x2 = x1;
            x1 = x0;
            y2 = y1;
            y1 = y0;
            *it = y0;
        }
    };
    pass(output.begin(), output.end());
    pass(output.rbegin(), output.rend());
    return output;
}

HeadInjury headInjuryCriterion(std::span<const double> acceleration, double period, double window) {
    HeadInjury best;
    const std::size_t n = acceleration.size();
    if (n < 2 || period <= 0)
        return best;
    // Trapezoidal integral of the acceleration up to each sample.
    std::vector<double> integral(n, 0.0);
    for (std::size_t i = 1; i < n; ++i)
        integral[i] = integral[i - 1] + 0.5 * (std::abs(acceleration[i - 1]) + std::abs(acceleration[i])) * period;
    const std::size_t span = std::max<std::size_t>(1, static_cast<std::size_t>(std::floor(window / period + 1e-9)));
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const std::size_t last = std::min(n - 1, i + span);
        for (std::size_t j = i + 1; j <= last; ++j) {
            const double duration = static_cast<double>(j - i) * period;
            const double mean = (integral[j] - integral[i]) / duration;
            const double value = duration * std::pow(mean, 2.5);
            if (value > best.value)
                best = {value, static_cast<double>(i) * period, static_cast<double>(j) * period};
        }
    }
    return best;
}

double sustainedLevel(std::span<const double> samples, double period, double duration) {
    const std::size_t n = samples.size();
    if (n == 0 || period <= 0)
        return 0;
    const std::size_t span = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(duration / period - 1e-9)) + 1);
    if (span > n)
        return 0;
    // Sliding minimum with a monotonic queue of indices.
    std::deque<std::size_t> queue;
    double best = 0;
    for (std::size_t i = 0; i < n; ++i) {
        while (!queue.empty() && samples[queue.back()] >= samples[i])
            queue.pop_back();
        queue.push_back(i);
        if (queue.front() + span <= i)
            queue.pop_front();
        if (i + 1 >= span)
            best = std::max(best, samples[queue.front()]);
    }
    return best;
}

double headInjuryRisk(double hic15) {
    if (hic15 <= 0)
        return 0;
    // NHTSA, AIS 3+: the normal law of (ln(HIC15) - 7.45231) / 0.73998.
    const double z = (std::log(hic15) - 7.45231) / 0.73998;
    return 0.5 * std::erfc(-z / std::numbers::sqrt2);
}

}  // namespace impactsim
