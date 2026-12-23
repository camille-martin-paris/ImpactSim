// SPDX-License-Identifier: Apache-2.0
module impactsim.model;

import std;
import impactsim.core;

namespace impactsim {

namespace materials {
Material mildSteel() { return {"mild steel", 7850, 210e9, 0.30, 180e6, 1.2e9}; }
Material highStrengthSteel() { return {"dual-phase steel", 7850, 210e9, 0.30, 420e6, 1.8e9}; }
Material boronSteel() { return {"press-hardened steel", 7850, 210e9, 0.30, 1100e6, 2.5e9}; }
Material aluminium() { return {"cast aluminium", 2700, 70e9, 0.33, 240e6, 0.6e9}; }
Material laminatedGlass() { return {"laminated glass", 2500, 70e9, 0.22, 60e6, 0.0, 0.004, true}; }
Material temperedGlass() { return {"tempered glass", 2500, 70e9, 0.22, 120e6, 0.0, 0.006, true}; }
Material polymer() { return {"polypropylene", 950, 1.6e9, 0.40, 28e6, 0.05e9}; }
Material rubber() { return {"tyre", 1150, 0.08e9, 0.45, 12e6, 0.02e9}; }
}  // namespace materials

std::uint32_t Mesh::addNode(const Vec3& position, std::uint8_t nodeFlags) {
    nodes.push_back(position);
    addedMass.push_back(0.0);
    flags.push_back(nodeFlags);
    return static_cast<std::uint32_t>(nodes.size() - 1);
}

std::vector<double> Mesh::lumpedMasses() const {
    std::vector<double> mass(addedMass);
    for (const Triangle& triangle : triangles) {
        const Part& part = parts[triangle.part];
        const Vec3& a = nodes[triangle.nodes[0]];
        const double area = 0.5 * length(cross(nodes[triangle.nodes[1]] - a, nodes[triangle.nodes[2]] - a));
        const double third = area * part.thickness * materials[part.material].density / 3.0;
        for (const std::uint32_t node : triangle.nodes)
            mass[node] += third;
    }
    for (const Link& link : links) {
        const double half = 0.5 * length(nodes[link.b] - nodes[link.a]) * link.area * materials[link.material].density;
        mass[link.a] += half;
        mass[link.b] += half;
    }
    return mass;
}

double Mesh::totalMass() const {
    const auto mass = lumpedMasses();
    return std::accumulate(mass.begin(), mass.end(), 0.0);
}

std::pair<Vec3, Vec3> Mesh::bounds() const {
    if (nodes.empty())
        return {};
    Vec3 low = nodes.front(), high = nodes.front();
    for (const Vec3& node : nodes) {
        low = componentMin(low, node);
        high = componentMax(high, node);
    }
    return {low, high};
}

void Mesh::place(double yaw, const Vec3& translation) {
    place(Quat::fromAxisAngle({0, 0, 1}, yaw), translation);
}

void Mesh::place(const Quat& rotation, const Vec3& translation) {
    for (Vec3& node : nodes)
        node = rotation.rotate(node) + translation;
}

std::string toWavefrontObj(const Mesh& mesh, std::span<const Vec3> positions) {
    const std::span<const Vec3> points = positions.size() == mesh.nodes.size() ? positions : std::span<const Vec3>(mesh.nodes);
    std::string text = "# ImpactSim\n";
    for (const Vec3& p : points)
        text += std::format("v {:.5f} {:.5f} {:.5f}\n", p.x, p.y, p.z);
    for (std::uint32_t part = 0; part < mesh.parts.size(); ++part) {
        std::string group = mesh.parts[part].name;
        std::ranges::replace(group, ' ', '_');
        text += std::format("g {}\n", group);
        for (const Triangle& triangle : mesh.triangles)
            if (triangle.part == part)
                text += std::format("f {} {} {}\n", triangle.nodes[0] + 1, triangle.nodes[1] + 1, triangle.nodes[2] + 1);
    }
    text += "g links\n";
    for (const Link& link : mesh.links)
        text += std::format("l {} {}\n", link.a + 1, link.b + 1);
    return text;
}

std::string_view name(VehicleKind kind) {
    switch (kind) {
    case VehicleKind::cityCar: return "cityCar";
    case VehicleKind::sedan: return "sedan";
    case VehicleKind::suv: return "suv";
    case VehicleKind::van: return "van";
    }
    return "sedan";
}
std::string_view name(ScenarioKind kind) {
    switch (kind) {
    case ScenarioKind::fullWidthFrontal: return "fullWidthFrontal";
    case ScenarioKind::offsetDeformable: return "offsetDeformable";
    case ScenarioKind::smallOverlap: return "smallOverlap";
    case ScenarioKind::frontalPole: return "frontalPole";
    case ScenarioKind::sidePole: return "sidePole";
    case ScenarioKind::obliqueWall: return "obliqueWall";
    case ScenarioKind::vehicleToVehicle: return "vehicleToVehicle";
    }
    return "fullWidthFrontal";
}
std::string_view name(SolverKind kind) {
    switch (kind) {
    case SolverKind::lumpedParameter: return "lumpedParameter";
    case SolverKind::massSpring: return "massSpring";
    case SolverKind::finiteElement: return "finiteElement";
    case SolverKind::positionBased: return "positionBased";
    }
    return "finiteElement";
}
std::string_view name(ObstacleKind kind) {
    switch (kind) {
    case ObstacleKind::rigidWall: return "rigidWall";
    case ObstacleKind::deformableBarrier: return "deformableBarrier";
    case ObstacleKind::rigidBarrier: return "rigidBarrier";
    case ObstacleKind::pole: return "pole";
    case ObstacleKind::surface: return "surface";
    }
    return "rigidWall";
}

std::string_view name(DummyKind kind) {
    switch (kind) {
    case DummyKind::adult: return "adult";
    case DummyKind::child6: return "child6";
    case DummyKind::child3: return "child3";
    }
    return "adult";
}

std::array<Seating, 4> seating(const Scenario& scenario) {
    OccupantSetup driver = scenario.driver;
    driver.dummy = DummyKind::adult;
    return {{{"driver", driver}, {"passenger", scenario.passenger}, {"rearLeft", scenario.rearLeft}, {"rearRight", scenario.rearRight}}};
}

std::string_view name(PaneKind kind) {
    switch (kind) {
    case PaneKind::windscreen: return "windscreen";
    case PaneKind::rearWindow: return "rearWindow";
    case PaneKind::frontLeft: return "frontLeft";
    case PaneKind::frontRight: return "frontRight";
    case PaneKind::rearLeft: return "rearLeft";
    case PaneKind::rearRight: return "rearRight";
    }
    return "windscreen";
}

}  // namespace impactsim
