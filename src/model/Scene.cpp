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
    if (kind == ObstacleKind::surface) {
        constexpr std::pair<double, Vec3> clear{1e3, Vec3{-1, 0, 0}};
        if (gridY < 2 || gridZ < 2 || surface.size() != std::size_t{gridY} * gridZ)
            return clear;
        const double stepY = 2 * halfExtent.y / (gridY - 1), stepZ = 2 * halfExtent.z / (gridZ - 1);
        const double u = (p.y - centre.y + halfExtent.y) / stepY, w = (p.z - centre.z + halfExtent.z) / stepZ;
        if (!(u >= 0 && w >= 0 && u < gridY - 1 && w < gridZ - 1))
            return clear;
        const auto iy = static_cast<std::uint32_t>(u), iz = static_cast<std::uint32_t>(w);
        const double fy = u - iy, fz = w - iz;
        const std::size_t corner = std::size_t{iz} * gridY + iy;
        const double a = static_cast<double>(surface[corner]), b = static_cast<double>(surface[corner + 1]), c = static_cast<double>(surface[corner + gridY]), d = static_cast<double>(surface[corner + gridY + 1]);
        if (!std::isfinite(a + b + c + d))
            return clear;
        const double x = (a * (1 - fy) + b * fy) * (1 - fz) + (c * (1 - fy) + d * fy) * fz;
        const double slopeY = ((b - a) * (1 - fz) + (d - c) * fz) / stepY, slopeZ = ((c - a) * (1 - fy) + (d - b) * fy) / stepZ;
        const double steep = std::sqrt(1 + slopeY * slopeY + slopeZ * slopeZ);
        const double depth = (p.x - x) / steep;
        const Vec3 normal = Vec3{-1, slopeY, slopeZ} / steep;
        if (depth <= 0)
            return {-depth, normal};
        // Behind the surface: what came in by its edge leaves by its edge.
        const auto in = [&](std::size_t i) { return static_cast<double>(inset[i]); };
        const double edge = (in(corner) * (1 - fy) + in(corner + 1) * fy) * (1 - fz) + (in(corner + gridY) * (1 - fy) + in(corner + gridY + 1) * fy) * fz;
        if (edge >= depth)
            return {-depth, normal};
        const Vec3 away{0, -((in(corner + 1) - in(corner)) * (1 - fz) + (in(corner + gridY + 1) - in(corner + gridY)) * fz) / stepY,
                        -((in(corner + gridY) - in(corner)) * (1 - fy) + (in(corner + gridY + 1) - in(corner + 1)) * fy) / stepZ};
        return {-edge, normalized(away, normal)};
    }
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
    if (kind == ObstacleKind::surface)
        return {-1, 0, 0};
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

/// Stands a mesh on the ground; returns how far it was lifted.
double ground(Mesh& mesh) {
    const double lift = -mesh.bounds().first.z;
    for (Vec3& node : mesh.nodes)
        node.z += lift;
    return lift;
}

/// A grid of points over y and z, on which the fronts of two vehicles are compared.
struct Lattice {
    double lowY = 0, lowZ = 0, step = 0.04;
    std::uint32_t countY = 0, countZ = 0;
    [[nodiscard]] std::size_t size() const { return std::size_t{countY} * countZ; }
};

/// The front of a vehicle seen along X: at each point of the lattice, the largest `x` of its skin, or nothing. `where`
/// gives the position of a node.
template <typename Where>
std::vector<float> frontOf(const Mesh& mesh, const Lattice& lattice, Where&& where) {
    constexpr float none = std::numeric_limits<float>::quiet_NaN();
    std::vector<float> front(lattice.size(), none);
    for (const Triangle& triangle : mesh.triangles) {
        const Vec3 a = where(mesh.nodes[triangle.nodes[0]]), b = where(mesh.nodes[triangle.nodes[1]]), c = where(mesh.nodes[triangle.nodes[2]]);
        const double area = (b.y - a.y) * (c.z - a.z) - (c.y - a.y) * (b.z - a.z);
        if (std::abs(area) < 1e-9)
            continue;
        const auto index = [&](double value, double low, std::uint32_t count, double round) {
            return static_cast<std::uint32_t>(std::clamp(std::floor((value - low) / lattice.step + round), 0.0, static_cast<double>(count - 1)));
        };
        const std::uint32_t y0 = index(std::min({a.y, b.y, c.y}), lattice.lowY, lattice.countY, 0), y1 = index(std::max({a.y, b.y, c.y}), lattice.lowY, lattice.countY, 1);
        const std::uint32_t z0 = index(std::min({a.z, b.z, c.z}), lattice.lowZ, lattice.countZ, 0), z1 = index(std::max({a.z, b.z, c.z}), lattice.lowZ, lattice.countZ, 1);
        for (std::uint32_t iz = z0; iz <= z1; ++iz)
            for (std::uint32_t iy = y0; iy <= y1; ++iy) {
                const double y = lattice.lowY + iy * lattice.step, z = lattice.lowZ + iz * lattice.step;
                const double u = ((b.y - y) * (c.z - z) - (c.y - y) * (b.z - z)) / area, v = ((c.y - y) * (a.z - z) - (a.y - y) * (c.z - z)) / area;
                const double w = 1 - u - v;
                if (u < -1e-3 || v < -1e-3 || w < -1e-3)
                    continue;
                float& here = front[std::size_t{iz} * lattice.countY + iy];
                const auto x = static_cast<float>(u * a.x + v * b.x + w * c.x);
                if (!(here >= x))
                    here = x;
            }
    }
    // A point that the skin misses between two elements takes the value of those around it.
    std::vector<float> filled = front;
    for (std::uint32_t iz = 1; iz + 1 < lattice.countZ; ++iz)
        for (std::uint32_t iy = 1; iy + 1 < lattice.countY; ++iy) {
            const std::size_t at = std::size_t{iz} * lattice.countY + iy;
            if (std::isfinite(front[at]))
                continue;
            float sum = 0;
            int count = 0;
            for (const std::size_t other : {at - 1, at + 1, at - lattice.countY, at + lattice.countY, at - lattice.countY - 1, at - lattice.countY + 1,
                                            at + lattice.countY - 1, at + lattice.countY + 1})
                if (std::isfinite(front[other])) {
                    sum += front[other];
                    ++count;
                }
            if (count >= 6)
                filled[at] = sum / static_cast<float>(count);
        }
    return filled;
}

/// The surface where two vehicles meet, as the first one sees it: at each point of the lattice where both show a front,
/// halfway between the two.
Obstacle meetingSurface(const Lattice& lattice, std::vector<float> surface) {
    Obstacle result;
    result.kind = ObstacleKind::surface;
    result.gridY = lattice.countY;
    result.gridZ = lattice.countZ;
    float low = std::numeric_limits<float>::max(), high = std::numeric_limits<float>::lowest();
    for (const float x : surface)
        if (std::isfinite(x)) {
            low = std::min(low, x);
            high = std::max(high, x);
        }
    if (low > high)
        low = high = 0;
    result.halfExtent = {0.5 * static_cast<double>(high - low) + 0.3, 0.5 * lattice.step * (lattice.countY - 1), 0.5 * lattice.step * (lattice.countZ - 1)};
    result.centre = {0.5 * static_cast<double>(high + low), lattice.lowY + result.halfExtent.y, lattice.lowZ + result.halfExtent.z};
    // How far each point is from the edge of the surface, by a few sweeps over the grid.
    std::vector<float> inset(surface.size(), 0.0f);
    const auto step = static_cast<float>(lattice.step);
    for (std::size_t i = 0; i < surface.size(); ++i)
        inset[i] = std::isfinite(surface[i]) ? 1e3f : 0.0f;
    const auto relax = [&](std::uint32_t iy, std::uint32_t iz) {
        const std::size_t at = std::size_t{iz} * lattice.countY + iy;
        if (iy == 0 || iz == 0 || iy + 1 == lattice.countY || iz + 1 == lattice.countZ) {
            inset[at] = 0;
            return;
        }
        for (const auto& [other, cost] : {std::pair{at - 1, step}, std::pair{at + 1, step}, std::pair{at - lattice.countY, step}, std::pair{at + lattice.countY, step},
                                          std::pair{at - lattice.countY - 1, 1.414f * step}, std::pair{at - lattice.countY + 1, 1.414f * step},
                                          std::pair{at + lattice.countY - 1, 1.414f * step}, std::pair{at + lattice.countY + 1, 1.414f * step}})
            inset[at] = std::min(inset[at], inset[other] + cost);
    };
    for (int sweep = 0; sweep < 2; ++sweep) {
        for (std::uint32_t iz = 0; iz < lattice.countZ; ++iz)
            for (std::uint32_t iy = 0; iy < lattice.countY; ++iy)
                relax(iy, iz);
        for (std::uint32_t iz = lattice.countZ; iz-- > 0;)
            for (std::uint32_t iy = lattice.countY; iy-- > 0;)
                relax(iy, iz);
    }
    // The surface ends one step before the first point without one: there, a node that comes in by the edge finds no depth.
    for (float& value : inset)
        value = std::max(0.0f, value - step);
    result.surface = std::move(surface);
    result.inset = std::move(inset);
    return result;
}

/// The same surface as the opponent sees it, in its own frame.
Obstacle mirrored(const Obstacle& surface, double lateral) {
    Obstacle result = surface;
    result.centre = {-surface.centre.x, lateral - surface.centre.y, surface.centre.z};
    for (std::uint32_t iz = 0; iz < surface.gridZ; ++iz)
        for (std::uint32_t iy = 0; iy < surface.gridY; ++iy) {
            const std::size_t from = std::size_t{iz} * surface.gridY + (surface.gridY - 1 - iy), to = std::size_t{iz} * surface.gridY + iy;
            result.surface[to] = -surface.surface[from];
            result.inset[to] = surface.inset[from];
        }
    return result;
}

/// A vehicle turned by `yaw` about the vertical, its nose lifted by `elevation`.
Quat attitudeOf(double yaw, double elevation) {
    return Quat::fromAxisAngle({0, 0, 1}, yaw) * Quat::fromAxisAngle({0, 1, 0}, -elevation);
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
    scene.vehicleYaw = scenario.azimuth;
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
        scene.vehicleYaw = -degrees(75) + scenario.azimuth;
        obstacle.kind = ObstacleKind::pole;
        obstacle.radius = 0.127;
        obstacle.halfExtent = {obstacle.radius, obstacle.radius, 1.2};
        const Seat& driver = scene.vehicle.seats.front();
        const Vec3 head = attitudeOf(scene.vehicleYaw, scenario.elevation).rotate(driver.hPoint + Vec3{-0.20, 0, 0.6});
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
        Opponent& opponent = scene.opponent.emplace();
        VehicleSpec other = vehicleSpec(scenario.opponent);
        other.meshSize = spec.meshSize;
        // The two vehicles are told apart by their paint.
        if (scenario.opponent == scenario.vehicle)
            other.colour = {0.16f, 0.30f, 0.52f};
        opponent.vehicle = buildVehicle(other);
        opponent.speed = scenario.opponentSpeed;
        break;
    }
    }

    // Place the vehicle on its wheels, with its attitude.
    scene.attitude = attitudeOf(scene.vehicleYaw, scenario.elevation);
    Mesh& mesh = scene.vehicle.mesh;
    mesh.place(scene.attitude, {});
    scene.vehicleOrigin = {0, 0, ground(mesh)};
    if (!scene.opponent) {
        // Bring it along X until a small gap separates it from the obstacle.
        scene.vehicleOrigin += bringTo(mesh, obstacle);
        return scene;
    }

    Opponent& opponent = *scene.opponent;
    Mesh& theirs = opponent.vehicle.mesh;
    theirs.place(attitudeOf(scenario.opponentAzimuth, scenario.opponentElevation), {});
    ground(theirs);
    // The two drivers' sides meet: with less than a full overlap, each vehicle is offset to its own right.
    const auto [lowA, highA] = mesh.bounds();
    const auto [lowB, highB] = theirs.bounds();
    opponent.lateral = (lowA.y + highA.y) / 2 + (lowB.y + highB.y) / 2 + (1 - overlap) * (highA.y - lowA.y + highB.y - lowB.y) / 2;
    // Nose to nose at x = 0, the fronts of both are read on the same grid.
    for (Vec3& node : mesh.nodes)
        node.x -= highA.x;
    for (Vec3& node : theirs.nodes)
        node.x -= highB.x;
    scene.vehicleOrigin.x -= highA.x;
    Lattice lattice;
    lattice.lowY = std::min(lowA.y, opponent.lateral - highB.y) - 2 * lattice.step;
    lattice.lowZ = -2 * lattice.step;
    lattice.countY = static_cast<std::uint32_t>((std::max(highA.y, opponent.lateral - lowB.y) - lattice.lowY) / lattice.step) + 4;
    lattice.countZ = static_cast<std::uint32_t>((std::max(highA.z, highB.z) - lattice.lowZ) / lattice.step) + 4;
    const std::vector<float> ours = frontOf(mesh, lattice, [](const Vec3& p) { return p; });
    // Of the opponent, seen from the world: the nearest of its skin, which is the largest x of its own frame.
    const std::vector<float> facing = frontOf(theirs, lattice, [&](const Vec3& p) { return Vec3{p.x, opponent.lateral - p.y, p.z}; });
    float nearest = std::numeric_limits<float>::max();
    std::size_t where = 0, shared = 0, countA = 0, countB = 0;
    for (std::size_t i = 0; i < ours.size(); ++i) {
        countA += std::isfinite(ours[i]);
        countB += std::isfinite(facing[i]);
        if (!std::isfinite(ours[i] + facing[i]))
            continue;
        ++shared;
        // The gap between the two skins along X, were both noses at x = 0.
        const float between = -facing[i] - ours[i];
        if (between < nearest) {
            nearest = between;
            where = i;
        }
    }
    scene.facing = countA ? static_cast<double>(shared) / static_cast<double>(countA) : 0.0;
    opponent.facing = countB ? static_cast<double>(shared) / static_cast<double>(countB) : 0.0;
    // Each vehicle then stands back so that a small gap is left where they are nearest, on either side of x = 0.
    constexpr double gap = 0.03;
    const double shiftA = (shared ? -static_cast<double>(ours[where]) : 0.0) - gap, shiftB = (shared ? -static_cast<double>(facing[where]) : 0.0) - gap;
    for (Vec3& node : mesh.nodes)
        node.x += shiftA;
    for (Vec3& node : theirs.nodes)
        node.x += shiftB;
    scene.vehicleOrigin.x += shiftA;
    // The surface lies halfway between the two skins, and clear of both: where a skin steps back, between two points of
    // the grid, the surface stays in front of what stands around.
    std::vector<float> surface(ours.size(), std::numeric_limits<float>::quiet_NaN());
    constexpr float clear = 0.006f;
    for (std::uint32_t iz = 1; iz + 1 < lattice.countZ; ++iz)
        for (std::uint32_t iy = 1; iy + 1 < lattice.countY; ++iy) {
            const std::size_t i = std::size_t{iz} * lattice.countY + iy;
            if (!std::isfinite(ours[i] + facing[i]))
                continue;
            float foremost = ours[i], theirForemost = facing[i];
            for (const std::size_t row : {i - lattice.countY, i, i + lattice.countY})
                for (const std::size_t other : {row - 1, row, row + 1}) {
                    if (std::isfinite(ours[other]))
                        foremost = std::max(foremost, ours[other]);
                    if (std::isfinite(facing[other]))
                        theirForemost = std::max(theirForemost, facing[other]);
                }
            const float low = foremost + static_cast<float>(shiftA) + clear, high = -(theirForemost + static_cast<float>(shiftB)) - clear;
            const float middle = 0.5f * ((ours[i] + static_cast<float>(shiftA)) - (facing[i] + static_cast<float>(shiftB)));
            surface[i] = low <= high ? std::clamp(middle, low, high) : 0.5f * (low + high);
        }
    obstacle = meetingSurface(lattice, std::move(surface));
    obstacle.standoff = gap;
    opponent.obstacle = mirrored(obstacle, opponent.lateral);

    opponent.first = mesh;
    opponent.firstNode = static_cast<std::uint32_t>(mesh.nodes.size());
    opponent.firstTriangle = static_cast<std::uint32_t>(mesh.triangles.size());
    append(mesh, opponent);
    return scene;
}

}  // namespace impactsim
