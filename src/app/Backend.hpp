// SPDX-License-Identifier: Apache-2.0
// What the interface asks of the engine, in plain types. The engine is written in modules and the host of the interface
// includes WebFront: this header is what both can see.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace impactsim::app {

/// A picture of the simulation, drawn for the interface.
struct Picture {
    std::uint32_t width = 0, height = 0;
    double time = 0;                  ///< s, the instant drawn
    double fringeMaximum = 0;         ///< the value at the top of the colour scale, 0 without one
    std::vector<std::uint8_t> bytes;  ///< JPEG; empty when nothing could be drawn
};

class Backend {
public:
    Backend();
    ~Backend();
    Backend(const Backend&) = delete;
    Backend& operator=(const Backend&) = delete;

    /// Scenarios, vehicles, solvers, views and colour scales, as JSON.
    [[nodiscard]] std::string catalogue() const;

    /// Starts a simulation, which replaces the one in progress. In order: scenario, vehicle, solver, speed (km/h),
    /// overlap (0 to 1), duration (s), mesh size (m), then present, belted and airbag for the driver and for the passenger.
    void run(const std::vector<double>& parameters);

    /// Where the simulation is, as JSON: state, progress, computed time, summary.
    [[nodiscard]] std::string status() const;
    /// Time histories and injury criteria, as JSON.
    [[nodiscard]] std::string results() const;

    /// Asks for a picture and returns a ticket for it. In order: view, yaw, pitch, distance, pan x y z, width, height,
    /// time (s), edges, obstacle, occupants, floor, shadows, colour scale, bands, top of the scale, JPEG quality, follow
    /// the vehicle, field of view.
    [[nodiscard]] std::uint64_t request(const std::vector<double>& view);
    /// The picture of a ticket once it is drawn; a ticket is collected once.
    [[nodiscard]] std::optional<Picture> collect(std::uint64_t ticket);

private:
    struct State;
    std::unique_ptr<State> state;
};

/// Where the interface is shown.
enum class Display : int {
    window,   ///< a window of its own; the browser of the system when this session cannot open one
    browser,  ///< the browser of the system
    none,     ///< nowhere: the interface is only served
};

/// Serves the interface until its window is closed or the program is interrupted. Returns the exit code.
int serve(const std::string& port, Display display, const std::string& interfaceDirectory);

}  // namespace impactsim::app
