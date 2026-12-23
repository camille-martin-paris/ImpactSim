// SPDX-License-Identifier: Apache-2.0
// A lumped-parameter model, after Kamal (1970): three masses on a line (front structure, powertrain, body) joined by
// crush springs with a plateau force and an elastic unloading. It gives the deceleration pulse of a vehicle in a fraction
// of a second, which is why it is still the tool of a first sizing.
//
// The model has three degrees of freedom; the mesh shown is deformed from them by a kinematic rule (the structure folds
// from the front, down to a compacted fraction of its length), so that the same views apply to every method. Stress and
// plastic strain on that mesh are indications of where the crush is, not results.
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim::physics {

namespace {

/// A crush spring: force against compression along a loading curve, unloading along an elastic line.
struct CrushSpring {
    double plateau = 0;        ///< N, reached after `rise`
    double rise = 0.03;        ///< m
    double hardening = 0;      ///< N/m along the plateau
    double capacity = 0.5;     ///< m of crush before the structure bottoms out
    double bottoming = 6e6;    ///< N/m beyond the capacity
    double unloading = 8e6;    ///< N/m
    double largest = 0;        ///< largest compression so far
    double work = 0;           ///< energy put in so far
    double force = 0;
    double last = 0;           ///< compression at the previous step

    [[nodiscard]] double loading(double compression) const {
        if (compression <= 0)
            return 0;
        if (compression < rise)
            return plateau * compression / rise;
        double value = plateau + hardening * (compression - rise);
        if (compression > capacity)
            value += bottoming * (compression - capacity);
        return value;
    }
    /// Force at `compression`, advancing the state.
    double advance(double compression) {
        const double before = force;
        if (compression >= largest) {
            force = loading(compression);
            work += 0.5 * (before + force) * (compression - last);
            largest = compression;
        } else {
            const double next = std::max(0.0, loading(largest) - unloading * (largest - compression));
            work += 0.5 * (before + next) * (compression - last);
            force = next;
        }
        last = compression;
        return force;
    }
    [[nodiscard]] double elastic() const { return 0.5 * force * force / unloading; }
};

class LumpedParameterSolver final : public StructuralSolver {
public:
    LumpedParameterSolver(const Mesh& mesh, const SolverOptions& solverOptions) : options(solverOptions), reference(mesh.nodes) {
        x = mesh.nodes;
        v.assign(x.size(), Vec3{});
        mass = mesh.lumpedMasses();
        failure.assign(mesh.triangles.size(), never);
        crushed.assign(x.size(), 0.0);
        for (const Vec3& p : reference) {
            leftY = std::max(leftY, p.y);
            rightY = std::min(rightY, p.y);
        }
        dt = options.timeStep > 0 ? options.timeStep : 2e-5;
        const double total = std::accumulate(mass.begin(), mass.end(), 0.0);
        const double scale = total / 1450.0;
        const double hood = options.vehicle ? options.vehicle->hoodLength : 1.1;
        const double engagement = std::clamp(options.engagement, 0.1, 1.0);

        double powertrain = 0;
        group.assign(x.size(), 0);
        std::vector<std::uint8_t> isPowertrain(x.size(), 0);
        for (const Triangle& triangle : mesh.triangles)
            if (mesh.parts[triangle.part].kind == PartKind::powertrain)
                for (const std::uint32_t node : triangle.nodes)
                    isPowertrain[node] = 1;
        frontX = -1e30;
        middleZ = 0;
        for (std::size_t i = 0; i < x.size(); ++i) {
            frontX = std::max(frontX, x[i].x);
            middleZ += x[i].z / static_cast<double>(x.size());
            if (isPowertrain[i]) {
                powertrain += mass[i];
                group[i] = 1;
            } else if (mesh.flags[i] & nodeWheel) {
                group[i] = 2;
            }
        }
        // A wheel moves as a whole: its nodes share the mean depth of the wheel.
        wheelDepth.assign(x.size(), 0.0);
        for (std::size_t i = 0; i < x.size(); ++i)
            if (group[i] == 2) {
                double sum = 0;
                int count = 0;
                for (std::size_t j = 0; j < x.size(); ++j)
                    if (group[j] == 2 && std::abs(x[j].y - x[i].y) < 0.4 && std::abs(x[j].x - x[i].x) < 0.9) {
                        sum += frontX - x[j].x;
                        ++count;
                    }
                wheelDepth[i] = sum / count;
            }

        if (options.sideImpact) {
            // The side of a body: doors and sill over a short distance, then the seats and the tunnel.
            masses = {0.04 * total, 0.0, 0.96 * total};
            structure = {.plateau = 115e3 * scale, .rise = 0.03, .hardening = 150e3 * scale, .capacity = 0.30, .bottoming = 9e6 * scale, .unloading = 6e7 * scale};
            hasPowertrain = false;
        } else {
            masses = {0.06 * total, powertrain, 0.94 * total - powertrain};
            structure = {.plateau = 185e3 * scale * engagement, .rise = 0.04, .hardening = 110e3 * scale * engagement, .capacity = 0.62 * hood,
                         .bottoming = 4e6 * scale, .unloading = 6e7 * scale};
            radiator = {.plateau = 28e3 * scale, .rise = 0.03, .hardening = 0, .capacity = 0.36 * hood, .bottoming = 6e6 * scale, .unloading = 6e7 * scale};
            mounts = {.plateau = 105e3 * scale, .rise = 0.02, .hardening = 250e3 * scale, .capacity = 0.22, .bottoming = 9e6 * scale, .unloading = 6e7 * scale};
            hasPowertrain = powertrain > 1;
        }
        if (options.obstacle) {
            gap = 1e30;
            for (const Vec3& node : x)
                gap = std::min(gap, options.obstacle->envelopeDistance(node));
            gap = std::max(gap, 0.0);
            if (options.columns || options.obstacle->kind == ObstacleKind::surface)
                readColumns();
            if (options.obstacle->kind == ObstacleKind::deformableBarrier) {
                crush.assign(std::size_t{options.obstacle->gridY} * options.obstacle->gridZ, 0.0f);
                // The face engaged is the overlap of the vehicle with the barrier.
                double low = 1e30, high = -1e30;
                for (const Vec3& node : x) {
                    low = std::min(low, node.y);
                    high = std::max(high, node.y);
                }
                const double width = std::max(0.1, std::min(high, options.obstacle->centre.y + options.obstacle->halfExtent.y) -
                                                        std::max(low, options.obstacle->centre.y - options.obstacle->halfExtent.y));
                barrierPlateau = options.obstacle->crushStrength * width * 2 * options.obstacle->halfExtent.z * 0.8;
            }
        }
    }

    void step() override {
        if (!started) {
            // The three masses start with the velocity given to the nodes.
            Vec3 mean;
            for (const Vec3& velocity : v)
                mean += velocity / static_cast<double>(v.size());
            speed = {mean.x, mean.x, mean.x};
            started = true;
        }
        std::array<double, 3> force{};
        rigidlyHeld = 0;
        impulse = {};
        const std::array<double, 3> speedBefore = speed;
        for (std::size_t i = 0; i < 3; ++i)
            force[i] = masses[i] * frameAcceleration.x;
        const double a = structure.advance(travel[2] - travel[0]);
        force[0] += a;
        force[2] -= a;
        if (hasPowertrain) {
            const double b = radiator.advance(travel[1] - travel[0]);
            force[0] += b;
            force[1] -= b;
            const double c = mounts.advance(travel[2] - travel[1]);
            force[1] += c;
            force[2] -= c;
        }
        // The front of the structure stays on the obstacle once it has reached it: the reaction is what holds it there. A
        // deformable face gives way at its plateau force until it is compacted.
        double wall = 0;
        const bool touching = options.obstacle && travel[0] >= gap + barrierCrush - 1e-9;
        if (touching && (force[0] > 0 || speed[0] > 0)) {
            const double holding = force[0] + masses[0] * std::max(0.0, speed[0]) / dt;
            const double compacted = 0.85 * options.obstacle->crushDepth;
            if (barrierPlateau > 0 && holding > barrierPlateau && barrierCrush < compacted) {
                wall = barrierPlateau;
                force[0] -= wall;
                speed[0] += force[0] / masses[0] * dt;
                const double advance = std::min(speed[0] * dt, compacted - barrierCrush);
                travel[0] += advance;
                barrierCrush += advance;
                crushEnergy += wall * advance;
            } else {
                // What the front mass still carried is lost in the impact.
                impactLoss += 0.5 * masses[0] * speed[0] * speed[0];
                impulse = {-masses[0] * speed[0], 0, 0};
                wall = force[0];
                speed[0] = 0;
                rigidlyHeld = masses[0];
            }
        } else {
            speed[0] += force[0] / masses[0] * dt;
            travel[0] += speed[0] * dt;
        }
        for (std::size_t i = 1; i < 3; ++i) {
            if (i == 1 && !hasPowertrain)
                continue;
            speed[i] += force[i] / masses[i] * dt;
            travel[i] += speed[i] * dt;
        }
        if (!hasPowertrain) {
            speed[1] = speed[2];
            travel[1] = travel[2];
        }
        // The inertial force of the frame works along the mean velocity of the step.
        for (std::size_t i = 0; i < 3; ++i)
            frameWork += masses[i] * frameAcceleration.x * 0.5 * (speedBefore[i] + speed[i]) * dt;
        now += dt;
        obstacleReaction = {-wall, 0, 0};
        if (!crush.empty())
            std::ranges::fill(crush, static_cast<float>(barrierCrush));
        deform();
    }

    [[nodiscard]] Energies energies() const override {
        Energies result;
        for (std::size_t i = 0; i < 3; ++i)
            result.kinetic += 0.5 * masses[i] * speed[i] * speed[i];
        if (!started)
            for (std::size_t i = 0; i < x.size(); ++i)
                result.kinetic += 0.5 * mass[i] * lengthSquared(v[i]);
        for (const CrushSpring* spring : {&structure, &radiator, &mounts}) {
            result.elastic += spring->elastic();
            result.plastic += spring->work - spring->elastic();
        }
        result.contact = impactLoss;
        result.barrier = crushEnergy;
        result.frame = frameWork;
        return result;
    }

    [[nodiscard]] Vec3 momentum() const override {
        if (!started)
            return StructuralSolver::momentum();
        return {masses[0] * speed[0] + masses[1] * speed[1] + masses[2] * speed[2], 0, 0};
    }

    void nodalFields(std::span<float> plasticStrain, std::span<float> stress) const override {
        for (std::size_t i = 0; i < x.size(); ++i) {
            plasticStrain[i] = static_cast<float>(0.5 * crushed[i]);
            stress[i] = static_cast<float>(crushed[i] * 250e6 * std::min(1.0, structure.force / std::max(1.0, structure.plateau)));
        }
    }

private:
    /// When the vehicle is not square to its travel, or meets a surface that is not a wall, each column of the structure
    /// along X is crushed from the moment the obstacle reaches its front: `lead` is how far the vehicle travels before
    /// that, and `depth` how far behind the front of its column each node is.
    void readColumns() {
        const Obstacle& obstacle = *options.obstacle;
        constexpr double cell = 0.08, spread = 0.7, far = 1e3;
        double lowY = 1e30, lowZ = 1e30, highY = -1e30, highZ = -1e30;
        for (const Vec3& p : reference) {
            lowY = std::min(lowY, p.y);
            highY = std::max(highY, p.y);
            lowZ = std::min(lowZ, p.z);
            highZ = std::max(highZ, p.z);
        }
        const auto countY = static_cast<std::size_t>((highY - lowY) / cell) + 1, countZ = static_cast<std::size_t>((highZ - lowZ) / cell) + 1;
        const auto cellOf = [&](const Vec3& p) {
            return std::min(countZ - 1, static_cast<std::size_t>((p.z - lowZ) / cell)) * countY + std::min(countY - 1, static_cast<std::size_t>((p.y - lowY) / cell));
        };
        std::vector<double> front(countY * countZ, -far), lead(countY * countZ, far);
        for (const Vec3& p : reference)
            front[cellOf(p)] = std::max(front[cellOf(p)], p.x);
        // A column that only holds the tail of the vehicle, at the edge of its outline, stands behind the front of those
        // beside it.
        {
            const std::vector<double> own = front;
            for (std::size_t c = 0; c < own.size(); ++c) {
                if (own[c] == -far)
                    continue;
                const std::size_t iy = c % countY, iz = c / countY;
                double beside = own[c];
                for (std::size_t jz = iz > 1 ? iz - 2 : 0; jz < std::min(countZ, iz + 3); ++jz)
                    for (std::size_t jy = iy > 1 ? iy - 2 : 0; jy < std::min(countY, iy + 3); ++jy)
                        beside = std::max(beside, own[jz * countY + jy]);
                if (own[c] < beside - 1.0)
                    front[c] = beside;
            }
        }
        for (std::size_t c = 0; c < front.size(); ++c) {
            if (front[c] == -far)
                continue;
            // March along X from the front of the column to the obstacle.
            const Vec3 from{front[c], lowY + (static_cast<double>(c % countY) + 0.5) * cell, lowZ + (static_cast<double>(c / countY) + 0.5) * cell};
            double travelled = 0;
            for (int pass = 0; pass < 96 && travelled < 4; ++pass) {
                const double distance = obstacle.envelopeDistance(from + Vec3{travelled, 0, 0});
                if (distance < 1e-3)
                    break;
                travelled += std::max(distance, 0.004);
            }
            lead[c] = travelled < 4 ? travelled : far;
        }
        // The vehicle is free until the first of its columns reaches the obstacle.
        const double first = std::ranges::min(lead);
        if (first < far) {
            // Two vehicles reach the surface where they meet at the same instant.
            gap = obstacle.kind == ObstacleKind::surface ? obstacle.standoff : first;
            for (double& value : lead)
                value = value < far ? value - first : far;
        }
        // Beside what the obstacle reaches, the structure follows, less and less with the distance.
        const auto relax = [&](std::size_t iy, std::size_t iz) {
            double& here = lead[iz * countY + iy];
            if (iy > 0)
                here = std::min(here, lead[iz * countY + iy - 1] + spread * cell);
            if (iy + 1 < countY)
                here = std::min(here, lead[iz * countY + iy + 1] + spread * cell);
            if (iz > 0)
                here = std::min(here, lead[(iz - 1) * countY + iy] + spread * cell);
            if (iz + 1 < countZ)
                here = std::min(here, lead[(iz + 1) * countY + iy] + spread * cell);
        };
        for (int sweep = 0; sweep < 2; ++sweep) {
            for (std::size_t iz = 0; iz < countZ; ++iz)
                for (std::size_t iy = 0; iy < countY; ++iy)
                    relax(iy, iz);
            for (std::size_t iz = countZ; iz-- > 0;)
                for (std::size_t iy = countY; iy-- > 0;)
                    relax(iy, iz);
        }
        columnLead.resize(reference.size());
        columnDepth.resize(reference.size());
        for (std::size_t i = 0; i < reference.size(); ++i) {
            columnLead[i] = lead[cellOf(reference[i])];
            columnDepth[i] = front[cellOf(reference[i])] - reference[i].x;
        }
        // A wheel moves as a whole.
        std::vector<double> wheelLead = columnLead, wheelFront = columnDepth;
        for (std::size_t i = 0; i < reference.size(); ++i)
            if (group[i] == 2) {
                double leads = 0, depths = 0;
                int count = 0;
                for (std::size_t j = 0; j < reference.size(); ++j)
                    if (group[j] == 2 && std::abs(reference[j].y - reference[i].y) < 0.4 && std::abs(reference[j].x - reference[i].x) < 0.9) {
                        leads += std::min(columnLead[j], 10.0);
                        depths += columnDepth[j];
                        ++count;
                    }
                wheelLead[i] = leads / count;
                wheelFront[i] = depths / count;
            }
        columnLead = std::move(wheelLead);
        columnDepth = std::move(wheelFront);
    }

    /// Crush of the structure in the column of a node: the full crush in front of the obstacle, less away from it.
    [[nodiscard]] double localCrush(const Vec3& p, double crushNow) const {
        if (!options.obstacle)
            return crushNow;
        const Obstacle& obstacle = *options.obstacle;
        constexpr double spread = 0.7;  // m of crush lost per metre away from the obstacle
        if (obstacle.kind == ObstacleKind::pole)
            return std::max(0.0, crushNow - spread * std::max(0.0, std::abs(p.y - obstacle.centre.y) - obstacle.radius));
        if (std::abs(obstacle.yaw) > 1e-6)
            return std::max(0.0, crushNow - std::tan(std::abs(obstacle.yaw)) * std::max(0.0, (obstacle.yaw > 0 ? leftY - p.y : p.y - rightY)));
        const double outside = std::max({0.0, p.y - obstacle.centre.y - obstacle.halfExtent.y, obstacle.centre.y - obstacle.halfExtent.y - p.y});
        return std::max(0.0, crushNow - spread * outside);
    }

    void deform() {
        constexpr double compacted = 0.28;   // length a folded structure keeps
        constexpr double wavelength = 0.13;  // of the folds, m
        const double crushNow = std::max(0.0, travel[2] - travel[0]);
        for (std::size_t i = 0; i < x.size(); ++i) {
            const Vec3& p = reference[i];
            double shift = travel[2];
            double fold = 0;
            if (group[i] == 1 && hasPowertrain) {
                shift = travel[1];
            } else {
                const bool columns = !columnLead.empty();
                const double depth = columns ? columnDepth[i] : group[i] == 2 ? wheelDepth[i] : frontX - p.x;
                const double local = columns ? std::max(0.0, crushNow - columnLead[i]) : localCrush(p, crushNow);
                const double length = local / (1 - compacted);
                if (depth < length) {
                    shift = travel[2] - local + (1 - compacted) * depth;
                    fold = group[i] == 0 ? std::min(1.0, (length - depth) / 0.10) : 0.0;
                }
            }
            crushed[i] = fold;
            Vec3 position = p + Vec3{shift, 0, 0};
            if (fold > 0) {
                // Folds push the skin in and out, like the lobes of a crushed tube.
                const Vec3 outward = normalized(Vec3{0, p.y, p.z - middleZ}, Vec3{0, 0, 1});
                position += outward * (0.035 * fold * std::sin(2 * pi * (frontX - p.x) / wavelength + 1.7 * p.y + 2.3 * p.z));
            }
            x[i] = position;
            v[i] = {group[i] == 1 && hasPowertrain ? speed[1] : fold > 0 ? speed[0] : speed[2], 0, 0};
        }
    }

    SolverOptions options;
    std::vector<Vec3> reference;
    std::vector<std::uint8_t> group;  ///< 0 structure, 1 powertrain, 2 wheel
    std::vector<double> wheelDepth;
    std::vector<double> columnLead, columnDepth;  ///< empty when the vehicle meets a wall squarely
    std::vector<double> crushed;
    std::array<double, 3> masses{}, travel{}, speed{};
    CrushSpring structure, radiator, mounts;
    bool hasPowertrain = true;
    bool started = false;
    double gap = 0, frontX = 0, middleZ = 0;
    double leftY = -1e30, rightY = 1e30;
    double barrierPlateau = 0, barrierCrush = 0, crushEnergy = 0, impactLoss = 0;
};

}  // namespace

std::unique_ptr<StructuralSolver> makeLumpedParameterSolver(const Mesh& mesh, const SolverOptions& options) {
    return std::make_unique<LumpedParameterSolver>(mesh, options);
}

}  // namespace impactsim::physics
