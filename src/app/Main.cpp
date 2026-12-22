// SPDX-License-Identifier: Apache-2.0
// The command line of ImpactSim.
import std;
import impactsim.core;
import impactsim.model;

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
    std::println("usage: impactsim model [--vehicle cityCar|sedan|suv|van] [--scenario <name>] [--mesh <metres>] [--obj <file>]");
    std::println("scenarios: fullWidthFrontal offsetDeformable smallOverlap frontalPole sidePole obliqueWall");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string_view> arguments(argv + 1, argv + argc);
    if (arguments.empty() || arguments[0] != "model")
        return usage();
    Scenario scenario = scenarioPreset(ScenarioKind::fullWidthFrontal);
    std::string objPath;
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
            scenario = scenarioPreset(*kind);
            scenario.vehicle = vehicle;
            scenario.meshSize = meshSize;
        } else if (arguments[i] == "--mesh") {
            scenario.meshSize = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--obj") {
            objPath = value();
        } else {
            return usage();
        }
    }
    const Scene scene = buildScene(scenario);
    const Mesh& mesh = scene.vehicle.mesh;
    const auto [low, high] = mesh.bounds();
    std::println("{} / {}: {} nodes, {} triangles, {} links, {} parts, {:.0f} kg", name(scenario.vehicle), name(scenario.kind), mesh.nodes.size(),
                 mesh.triangles.size(), mesh.links.size(), mesh.parts.size(), mesh.totalMass());
    std::println("bounds: x [{:.2f}, {:.2f}]  y [{:.2f}, {:.2f}]  z [{:.2f}, {:.2f}]", low.x, high.x, low.y, high.y, low.z, high.z);
    if (!objPath.empty()) {
        const std::string text = toWavefrontObj(mesh);
        if (!writeFile(objPath, std::span(reinterpret_cast<const std::uint8_t*>(text.data()), text.size()))) {
            std::println(std::cerr, "cannot write {}", objPath);
            return 1;
        }
    }
    return 0;
}
