// SPDX-License-Identifier: Apache-2.0
module impactsim.model;

import std;
import impactsim.core;

namespace impactsim {

namespace {

/// Signed distance and outward normal of a box with rounded edges, in its own frame.
std::pair<double, Vec3> roundedBox(const Vec3& p, const Vec3& halfExtent, double rounding) {
    const Vec3 inner{std::max(halfExtent.x - rounding, 1e-6), std::max(halfExtent.y - rounding, 1e-6), std::max(halfExtent.z - rounding, 1e-6)};
    const Vec3 q{std::abs(p.x) - inner.x, std::abs(p.y) - inner.y, std::abs(p.z) - inner.z};
    const Vec3 outside{std::max(q.x, 0.0), std::max(q.y, 0.0), std::max(q.z, 0.0)};
    const Vec3 sign{p.x < 0 ? -1.0 : 1.0, p.y < 0 ? -1.0 : 1.0, p.z < 0 ? -1.0 : 1.0};
    const double outsideLength = length(outside);
    if (outsideLength > 1e-12) {
        const Vec3 n = outside / outsideLength;
        return {outsideLength - rounding, Vec3{n.x * sign.x, n.y * sign.y, n.z * sign.z}};
    }
    // Inside: the nearest face decides.
    if (q.x >= q.y && q.x >= q.z)
        return {q.x - rounding, Vec3{sign.x, 0, 0}};
    if (q.y >= q.z)
        return {q.y - rounding, Vec3{0, sign.y, 0}};
    return {q.z - rounding, Vec3{0, 0, sign.z}};
}

}  // namespace

std::pair<double, Vec3> Obstacle::distance(const Vec3& p) const {
    if (kind == ObstacleKind::pole) {
        const double dx = p.x - centre.x, dy = p.y - centre.y;
        const double d = std::hypot(dx, dy);
        const Vec3 n = d > 1e-9 ? Vec3{dx / d, dy / d, 0} : Vec3{-1, 0, 0};
        if (p.z > centre.z + halfExtent.z)
            return {std::max(d - radius, p.z - centre.z - halfExtent.z), d > radius ? n : Vec3{0, 0, 1}};
        return {d - radius, n};
    }
    const Quat rotation = Quat::fromAxisAngle({0, 0, 1}, yaw);
    const auto [d, n] = roundedBox(rotation.inverseRotate(p - centre), halfExtent, kind == ObstacleKind::rigidBarrier ? radius : 0.0);
    return {d, rotation.rotate(n)};
}

Vec3 Obstacle::faceNormal() const {
    return Quat::fromAxisAngle({0, 0, 1}, yaw).rotate({-1, 0, 0});
}

double Obstacle::depthBehindFace(const Vec3& p) const {
    const Vec3 local = Quat::fromAxisAngle({0, 0, 1}, yaw).inverseRotate(p - centre);
    return local.x + halfExtent.x + crushDepth;
}

std::optional<std::uint32_t> Obstacle::faceCell(const Vec3& p) const {
    if (kind != ObstacleKind::deformableBarrier)
        return std::nullopt;
    const Vec3 local = Quat::fromAxisAngle({0, 0, 1}, yaw).inverseRotate(p - centre);
    if (std::abs(local.y) >= halfExtent.y || std::abs(local.z) >= halfExtent.z || local.x > -halfExtent.x)
        return std::nullopt;
    const auto cy = std::min<std::uint32_t>(gridY - 1, static_cast<std::uint32_t>((local.y + halfExtent.y) / (2 * halfExtent.y) * gridY));
    const auto cz = std::min<std::uint32_t>(gridZ - 1, static_cast<std::uint32_t>((local.z + halfExtent.z) / (2 * halfExtent.z) * gridZ));
    return cz * gridY + cy;
}

std::pair<double, Vec3> Obstacle::sideInset(const Vec3& p) const {
    const Quat rotation = Quat::fromAxisAngle({0, 0, 1}, yaw);
    const Vec3 local = rotation.inverseRotate(p - centre);
    const double insetY = halfExtent.y - std::abs(local.y), insetZ = halfExtent.z - std::abs(local.z);
    if (insetY < insetZ)
        return {insetY, rotation.rotate({0, local.y < 0 ? -1.0 : 1.0, 0})};
    return {insetZ, {0, 0, local.z < 0 ? -1.0 : 1.0}};
}

Vec3 Obstacle::cellCentre(std::uint32_t cell) const {
    const double y = -halfExtent.y + 2 * halfExtent.y * (static_cast<double>(cell % gridY) + 0.5) / gridY;
    const double z = -halfExtent.z + 2 * halfExtent.z * (static_cast<double>(cell / gridY) + 0.5) / gridZ;
    return centre + Quat::fromAxisAngle({0, 0, 1}, yaw).rotate({-halfExtent.x - crushDepth, y, z});
}

double Obstacle::envelopeDistance(const Vec3& p) const {
    if (kind != ObstacleKind::deformableBarrier)
        return distance(p).first;
    const Quat rotation = Quat::fromAxisAngle({0, 0, 1}, yaw);
    const Vec3 local = rotation.inverseRotate(p - centre) + Vec3{crushDepth / 2, 0, 0};
    return roundedBox(local, {halfExtent.x + crushDepth / 2, halfExtent.y, halfExtent.z}, 0.0).first;
}

Scenario scenarioPreset(ScenarioKind kind) {
    Scenario scenario;
    scenario.kind = kind;
    switch (kind) {
    case ScenarioKind::fullWidthFrontal:
        scenario.speed = kilometresPerHour(50); scenario.overlap = 1.0; scenario.duration = 0.14;
        break;
    case ScenarioKind::offsetDeformable:
        scenario.speed = kilometresPerHour(64); scenario.overlap = 0.40; scenario.duration = 0.18;
        break;
    case ScenarioKind::smallOverlap:
        scenario.speed = kilometresPerHour(64); scenario.overlap = 0.25; scenario.duration = 0.18;
        break;
    case ScenarioKind::frontalPole:
        scenario.speed = kilometresPerHour(50); scenario.overlap = 1.0; scenario.duration = 0.16;
        break;
    case ScenarioKind::sidePole:
        scenario.speed = kilometresPerHour(32); scenario.overlap = 1.0; scenario.duration = 0.14;
        break;
    case ScenarioKind::obliqueWall:
        scenario.speed = kilometresPerHour(48); scenario.overlap = 1.0; scenario.duration = 0.16;
        break;
    case ScenarioKind::vehicleToVehicle:
        scenario.speed = kilometresPerHour(50); scenario.opponentSpeed = kilometresPerHour(50); scenario.overlap = 1.0; scenario.duration = 0.16;
        break;
    }
    return scenario;
}

namespace {

/// Brings a mesh along X until a small gap separates it from the obstacle; returns how far it moved.
Vec3 bringTo(Mesh& mesh, const Obstacle& obstacle) {
    const double gap = 0.03;
    Vec3 shift{-3.0 - mesh.bounds().second.x, 0, 0};
    for (int pass = 0; pass < 40; ++pass) {
        double nearest = std::numeric_limits<double>::max();
        for (const Vec3& node : mesh.nodes)
            nearest = std::min(nearest, obstacle.envelopeDistance(node + shift));
        if (std::abs(nearest - gap) < 1e-4)
            break;
        shift.x += nearest - gap;
    }
    for (Vec3& node : mesh.nodes)
        node += shift;
    return shift;
}

/// The plane where two vehicles meet, as one of them sees it: a rigid face at x = 0 over the band of y they share.
Obstacle meetingPlane(double low, double high, bool whole) {
    Obstacle plane;
    plane.kind = whole ? ObstacleKind::rigidWall : ObstacleKind::rigidBarrier;
    plane.radius = whole ? 0.0 : 0.08;
    plane.halfExtent = {0.4, whole ? 1.9 : (high - low) / 2, 1.1};
    plane.centre = {plane.halfExtent.x, whole ? 0.0 : (low + high) / 2, plane.halfExtent.z};
    return plane;
}

/// Adds the opponent to the mesh of the scene, where it stands in the world.
void append(Mesh& mesh, const Opponent& opponent) {
    const Mesh& other = opponent.vehicle.mesh;
    const auto nodes = static_cast<std::uint32_t>(mesh.nodes.size()), parts = static_cast<std::uint32_t>(mesh.parts.size()),
               materials = static_cast<std::uint32_t>(mesh.materials.size());
    for (std::size_t i = 0; i < other.nodes.size(); ++i) {
        mesh.nodes.push_back(opponent.toWorld(other.nodes[i]));
        mesh.addedMass.push_back(other.addedMass[i]);
        // The passenger cell of the scene is that of the first vehicle.
        mesh.flags.push_back(static_cast<std::uint8_t>(other.flags[i] & ~nodeCabin));
    }
    for (Triangle triangle : other.triangles) {
        for (std::uint32_t& node : triangle.nodes)
            node += nodes;
        triangle.part += parts;
        mesh.triangles.push_back(triangle);
    }
    for (Link link : other.links) {
        link.a += nodes;
        link.b += nodes;
        link.material += materials;
        mesh.links.push_back(link);
    }
    for (Part part : other.parts) {
        part.material += materials;
        mesh.parts.push_back(std::move(part));
    }
    mesh.materials.insert(mesh.materials.end(), other.materials.begin(), other.materials.end());
}

}  // namespace

Scene buildScene(const Scenario& scenario) {
    Scene scene;
    VehicleSpec spec = vehicleSpec(scenario.vehicle);
    spec.meshSize = std::clamp(scenario.meshSize, 0.05, 0.30);
    scene.vehicle = buildVehicle(spec);
    scene.velocity = {scenario.speed, 0, 0};
    const double width = spec.width;
    const double overlap = std::clamp(scenario.overlap, 0.05, 1.0);
    Obstacle& obstacle = scene.obstacle;

    switch (scenario.kind) {
    case ScenarioKind::fullWidthFrontal:
        obstacle.kind = ObstacleKind::rigidWall;
        obstacle.halfExtent = {0.4, 1.9, 1.1};
        obstacle.centre = {obstacle.halfExtent.x, 0, obstacle.halfExtent.z};
        break;
    case ScenarioKind::offsetDeformable:
        // The barrier covers `overlap` of the width on the driver's side (left).
        obstacle.kind = ObstacleKind::deformableBarrier;
        obstacle.halfExtent = {0.45, 0.5, 0.325};
        obstacle.crushDepth = 0.45;
        obstacle.centre = {obstacle.crushDepth + obstacle.halfExtent.x, width / 2 - overlap * width + obstacle.halfExtent.y, 0.2 + obstacle.halfExtent.z};
        break;
    case ScenarioKind::smallOverlap:
        obstacle.kind = ObstacleKind::rigidBarrier;
        obstacle.halfExtent = {0.5, 0.5, 0.76};
        obstacle.radius = 0.15;
        obstacle.centre = {obstacle.halfExtent.x, width / 2 - overlap * width + obstacle.halfExtent.y, obstacle.halfExtent.z};
        break;
    case ScenarioKind::frontalPole:
        obstacle.kind = ObstacleKind::pole;
        obstacle.radius = 0.127;
        obstacle.halfExtent = {obstacle.radius, obstacle.radius, 1.2};
        obstacle.centre = {obstacle.radius, 0, 1.2};
        break;
    case ScenarioKind::sidePole: {
        // The vehicle travels sideways, its left side leading, 75 degrees from its own axis; the pole is in line with the
        // driver's head.
        scene.vehicleYaw = -degrees(75);
        obstacle.kind = ObstacleKind::pole;
        obstacle.radius = 0.127;
        obstacle.halfExtent = {obstacle.radius, obstacle.radius, 1.2};
        const Seat& driver = scene.vehicle.seats.front();
        const Vec3 head = Quat::fromAxisAngle({0, 0, 1}, scene.vehicleYaw).rotate(driver.hPoint + Vec3{-0.20, 0, 0.6});
        obstacle.centre = {obstacle.radius, head.y, 1.2};
        break;
    }
    case ScenarioKind::obliqueWall: {
        obstacle.kind = ObstacleKind::rigidWall;
        obstacle.halfExtent = {0.4, 2.6, 1.1};
        obstacle.yaw = degrees(30);
        // The driver's corner meets the wall first.
        obstacle.centre = Quat::fromAxisAngle({0, 0, 1}, obstacle.yaw).rotate({obstacle.halfExtent.x, 0, 0}) + Vec3{0, 0, obstacle.halfExtent.z};
        break;
    }
    case ScenarioKind::vehicleToVehicle: {
        // The two drivers' sides meet: with less than a full overlap, each vehicle is offset to its own right.
        Opponent& opponent = scene.opponent.emplace();
        VehicleSpec other = vehicleSpec(scenario.opponent);
        other.meshSize = spec.meshSize;
        // The two vehicles are told apart by their paint.
        if (scenario.opponent == scenario.vehicle)
            other.colour = {0.16f, 0.30f, 0.52f};
        opponent.vehicle = buildVehicle(other);
        opponent.speed = scenario.opponentSpeed;
        const bool whole = overlap > 0.99;
        opponent.lateral = whole ? 0.0 : (1 - overlap) * (width + other.width) / 2;
        const double low = std::max(-width / 2, opponent.lateral - other.width / 2), high = std::min(width / 2, opponent.lateral + other.width / 2);
        obstacle = meetingPlane(low, high, whole);
        opponent.obstacle = meetingPlane(opponent.lateral - high, opponent.lateral - low, whole);
        break;
    }
    }

    // Place the vehicle, then bring it along X until a small gap separates it from the obstacle.
    scene.vehicle.mesh.place(scene.vehicleYaw, {});
    scene.vehicleOrigin = bringTo(scene.vehicle.mesh, obstacle);
    if (scene.opponent) {
        Opponent& opponent = *scene.opponent;
        bringTo(opponent.vehicle.mesh, opponent.obstacle);
        opponent.first = scene.vehicle.mesh;
        opponent.firstNode = static_cast<std::uint32_t>(scene.vehicle.mesh.nodes.size());
        opponent.firstTriangle = static_cast<std::uint32_t>(scene.vehicle.mesh.triangles.size());
        append(scene.vehicle.mesh, opponent);
    }
    return scene;
}

}  // namespace impactsim
