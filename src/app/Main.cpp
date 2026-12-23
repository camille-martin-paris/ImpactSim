// SPDX-License-Identifier: Apache-2.0
// The command line of ImpactSim.
import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;

using namespace impactsim;

namespace {

template <typename Kind>
std::optional<Kind> parseKind(std::string_view text, int count) {
    for (int i = 0; i < count; ++i)
        if (name(static_cast<Kind>(i)) == text)
            return static_cast<Kind>(i);
    return std::nullopt;
}

int usage() {
    std::println("usage: impactsim model|run [options]");
    std::println("  --vehicle cityCar|sedan|suv|van");
    std::println("  --scenario fullWidthFrontal|offsetDeformable|smallOverlap|frontalPole|sidePole|obliqueWall");
    std::println("  --solver lumpedParameter|massSpring|finiteElement|positionBased");
    std::println("  --speed <km/h>  --mesh <metres>  --duration <seconds>");
    std::println("  --obj <file>    the mesh (model) or its last state (run) as Wavefront OBJ");
    std::println("  --csv <file>    time histories of a run");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string_view> arguments(argv + 1, argv + argc);
    if (arguments.empty() || (arguments[0] != "model" && arguments[0] != "run"))
        return usage();
    Scenario scenario = scenarioPreset(ScenarioKind::fullWidthFrontal);
    std::string objPath, csvPath;
    std::optional<double> speed, duration;
    for (std::size_t i = 1; i < arguments.size(); ++i) {
        const auto value = [&]() -> std::string_view { return i + 1 < arguments.size() ? arguments[++i] : std::string_view{}; };
        if (arguments[i] == "--vehicle") {
            const auto kind = parseKind<VehicleKind>(value(), 4);
            if (!kind)
                return usage();
            scenario.vehicle = *kind;
        } else if (arguments[i] == "--scenario") {
            const auto kind = parseKind<ScenarioKind>(value(), 6);
            if (!kind)
                return usage();
            const VehicleKind vehicle = scenario.vehicle;
            const double meshSize = scenario.meshSize;
            const SolverKind solver = scenario.solver;
            scenario = scenarioPreset(*kind);
            scenario.vehicle = vehicle;
            scenario.meshSize = meshSize;
            scenario.solver = solver;
        } else if (arguments[i] == "--mesh") {
            scenario.meshSize = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--solver") {
            const auto kind = parseKind<SolverKind>(value(), 4);
            if (!kind)
                return usage();
            scenario.solver = *kind;
        } else if (arguments[i] == "--speed") {
            speed = kilometresPerHour(std::atof(std::string(value()).c_str()));
        } else if (arguments[i] == "--duration") {
            duration = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--csv") {
            csvPath = value();
        } else if (arguments[i] == "--obj") {
            objPath = value();
        } else {
            return usage();
        }
    }
    if (speed)
        scenario.speed = *speed;
    if (duration)
        scenario.duration = *duration;
    const auto save = [](const std::string& path, const std::string& text) {
        if (writeFile(path, std::span(reinterpret_cast<const std::uint8_t*>(text.data()), text.size())))
            return true;
        std::println(std::cerr, "cannot write {}", path);
        return false;
    };

    if (arguments[0] == "run") {
        Simulation simulation(scenario);
        const Mesh& mesh = simulation.scene().vehicle.mesh;
        std::println("{} / {} / {}: {} nodes, {} triangles, {:.1f} km/h", name(scenario.vehicle), name(scenario.kind), name(scenario.solver),
                     mesh.nodes.size(), mesh.triangles.size(), toKilometresPerHour(scenario.speed));
        while (simulation.advance(0.5))
            ;
        const Summary summary = simulation.summary();
        if (simulation.diverged())
            std::println("the computation became unstable and was stopped at {:.1f} ms", simulation.frames().back().time * 1000);
        std::println("time step {:.2f} us, {} steps, {:.1f} s of computation, {:.1f} % of the mass redistributed", summary.timeStep * 1e6,
                     summary.steps, summary.wallTime, summary.redistributedMass * 100);
        std::println("peak deceleration {:.1f} g (CFC 60), mean {:.1f} g, dynamic crush {:.0f} mm, zero velocity at {:.1f} ms",
                     summary.peakDeceleration, summary.meanDeceleration, summary.dynamicCrush * 1000, summary.timeOfZeroVelocity * 1000);
        std::println("velocity change {:.1f} km/h, rebound {:.1f} km/h, peak barrier force {:.0f} kN, energy balance within {:.1f} %",
                     toKilometresPerHour(summary.velocityChange), toKilometresPerHour(summary.reboundVelocity), summary.peakBarrierForce / 1000,
                     summary.energyError * 100);
        if (!csvPath.empty()) {
            const Channels& c = simulation.channels();
            const auto filtered = simulation.filteredAcceleration();
            std::string text = "time_s,velocity_m_s,acceleration_g,acceleration_cfc60_g,displacement_m,barrier_force_N,kinetic_J,internal_J,dissipated_J,total_J\n";
            for (std::size_t i = 0; i < c.size(); ++i)
                text += std::format("{:.5f},{:.4f},{:.3f},{:.3f},{:.5f},{:.1f},{:.1f},{:.1f},{:.1f},{:.1f}\n", static_cast<double>(i) * c.period, c.velocity[i],
                                    c.acceleration[i], filtered[i], c.displacement[i], c.barrierForce[i], c.kineticEnergy[i], c.internalEnergy[i],
                                    c.dissipatedEnergy[i], c.totalEnergy[i]);
            if (!save(csvPath, text))
                return 1;
        }
        if (!objPath.empty()) {
            std::vector<Vec3> last;
            for (const Vec3f& p : simulation.frames().back().positions)
                last.emplace_back(Vec3(p));
            if (!save(objPath, toWavefrontObj(mesh, last)))
                return 1;
        }
        return simulation.diverged() ? 1 : 0;
    }

    const Scene scene = buildScene(scenario);
    const Mesh& mesh = scene.vehicle.mesh;
    const auto [low, high] = mesh.bounds();
    std::println("{} / {}: {} nodes, {} triangles, {} links, {} parts, {:.0f} kg", name(scenario.vehicle), name(scenario.kind), mesh.nodes.size(),
                 mesh.triangles.size(), mesh.links.size(), mesh.parts.size(), mesh.totalMass());
    std::println("bounds: x [{:.2f}, {:.2f}]  y [{:.2f}, {:.2f}]  z [{:.2f}, {:.2f}]", low.x, high.x, low.y, high.y, low.z, high.z);
    if (!objPath.empty() && !save(objPath, toWavefrontObj(mesh)))
        return 1;
    return 0;
}
