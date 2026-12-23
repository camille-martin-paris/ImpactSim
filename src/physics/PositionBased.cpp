// SPDX-License-Identifier: Apache-2.0
// Extended position-based dynamics (XPBD) with small steps.
//
// The same bars as the mass-spring network, but solved as compliant distance constraints on positions rather than as
// forces: the step is stable whatever the stiffness, which makes the method fit for a quick preview. Plastic flow is a
// change of the rest length when the force a constraint carries exceeds its yield force. Contact is a projection out of
// the obstacle.
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim::physics {

namespace {

struct Constraint {
    std::uint32_t a = 0, b = 0;
    double rest = 0, initial = 0;
    double compliance = 0;  ///< m/N
    double yield = 0;       ///< N
    double hardening = 0;   ///< N/m
    double worked = 0;
    double force = 0;
    double section = 1e-4;
    double failure = 1e30;
    std::array<std::uint32_t, 2> triangle{~0u, ~0u};
    bool broken = false;
};

class PositionBasedSolver final : public StructuralSolver {
public:
    PositionBasedSolver(const Mesh& mesh, const SolverOptions& solverOptions) : options(solverOptions), reference(mesh.nodes) {
        x = mesh.nodes;
        previous = x;
        v.assign(x.size(), Vec3{});
        mass = mesh.lumpedMasses();
        failure.assign(mesh.triangles.size(), never);
        dt = options.timeStep > 0 ? options.timeStep : 5e-5 * options.meshSize / 0.10;
        const auto add = [&](std::uint32_t a, std::uint32_t b, double stiffness, double yield, double hardening, double section) -> Constraint& {
            Constraint c;
            c.a = a;
            c.b = b;
            c.rest = c.initial = length(mesh.nodes[b] - mesh.nodes[a]);
            c.compliance = 1.0 / stiffness;
            c.yield = yield;
            c.hardening = hardening;
            c.section = section;
            constraints.push_back(c);
            return constraints.back();
        };
        for (const Edge& edge : buildEdges(mesh)) {
            const EdgeSection section = edgeSection(mesh, edge);
            Constraint& c = add(edge.a, edge.b, section.stiffness, section.yield, section.hardening, section.section);
            if (section.brittle) {
                c.failure = section.failure;
                c.triangle = {edge.triangle[0], edge.count > 1 ? edge.triangle[1] : ~0u};
            }
            const double rest = c.rest;
            if (edge.count == 2 && !section.brittle && length(mesh.nodes[edge.opposite[1]] - mesh.nodes[edge.opposite[0]]) > 1e-6) {
                const double foldRest = length(mesh.nodes[edge.opposite[1]] - mesh.nodes[edge.opposite[0]]);
                add(edge.opposite[0], edge.opposite[1], 0.10 * section.stiffness * rest / foldRest, 0.20 * section.yield, 0.10 * section.hardening,
                    0.10 * section.section);
            }
        }
        for (const Link& link : mesh.links) {
            const Material& material = mesh.materials[link.material];
            const double rest = length(mesh.nodes[link.b] - mesh.nodes[link.a]);
            add(link.a, link.b, std::min(material.young * link.area / rest, maximumLinkStiffness), material.yieldStress * link.area,
                material.hardeningModulus * link.area / rest, link.area);
        }
        count.assign(x.size(), 0);
        throughFace.assign(x.size(), 0);
        for (const Constraint& c : constraints) {
            ++count[c.a];
            ++count[c.b];
        }
        if (options.obstacle && options.obstacle->kind == ObstacleKind::deformableBarrier)
            crush.assign(std::size_t{options.obstacle->gridY} * options.obstacle->gridZ, 0.0f);
        initialKinetic = -1;
    }

    void step() override {
        if (initialKinetic < 0)
            initialKinetic = kinetic();
        const Vec3 gravity = options.gravity ? Vec3{0, 0, -standardGravity} : Vec3{};
        for (std::size_t i = 0; i < x.size(); ++i) {
            previous[i] = x[i];
            // What the inertial force of the frame gives the node is known here, before the constraints take their part.
            frameWork += mass[i] * dot(frameAcceleration, v[i] + frameAcceleration * (0.5 * dt)) * dt;
            v[i] += (gravity + frameAcceleration) * dt;
            x[i] += v[i] * dt;
        }
        // One pass over the constraints per small step.
        elastic = 0;
        const double inverse = 1.0 / (dt * dt);
        for (Constraint& c : constraints) {
            if (c.broken)
                continue;
            const Vec3 d = x[c.b] - x[c.a];
            const double l = length(d);
            if (l < 1e-9)
                continue;
            if (l - c.initial > c.failure * c.initial) {
                c.broken = true;
                c.force = 0;
                for (const std::uint32_t triangle : c.triangle)
                    if (triangle != ~0u && failure[triangle] == never)
                        failure[triangle] = static_cast<float>(now);
                continue;
            }
            const double wa = 1.0 / mass[c.a], wb = 1.0 / mass[c.b];
            const double scaled = c.compliance * inverse;
            double lambda = -(l - c.rest) / (wa + wb + scaled);
            double force = -lambda * inverse;  // tension positive
            const double limit = c.yield + c.hardening * c.worked;
            if (std::abs(force) > limit) {
                // The constraint yields: its rest length takes up what the yield force cannot hold.
                const double sign = force > 0 ? 1.0 : -1.0;
                const double flow = (std::abs(force) - limit) * (wa + wb + scaled) / inverse / (1.0 + c.hardening * (wa + wb + scaled) / inverse);
                c.rest = std::max(0.02 * c.initial, c.rest + sign * flow);
                c.worked += flow;
                plasticWork += limit * flow;
                lambda = -(l - c.rest) / (wa + wb + scaled);
                force = -lambda * inverse;
            }
            c.force = force;
            elastic += 0.5 * force * force * c.compliance;
            const Vec3 correction = d * (lambda / l);
            x[c.a] -= correction * wa;
            x[c.b] += correction * wb;
        }
        project();
        for (std::size_t i = 0; i < x.size(); ++i)
            v[i] = (x[i] - previous[i]) / dt;
        now += dt;
    }

    [[nodiscard]] Energies energies() const override {
        Energies result;
        result.kinetic = kinetic();
        result.elastic = elastic;
        if (options.gravity)
            for (std::size_t i = 0; i < x.size(); ++i)
                result.external += mass[i] * -standardGravity * (x[i].z - reference[i].z);
        // Projecting positions does not keep an account of work. What the structure absorbed is known from what the
        // motion lost; the split between plastic flow, the barrier and numerical dissipation follows the estimates made
        // along the way, scaled down if together they exceed it.
        const double start = initialKinetic < 0 ? result.kinetic : initialKinetic;
        result.frame = frameWork;
        const double absorbed = std::max(0.0, start + result.external + result.frame - result.kinetic - result.elastic);
        const double estimated = plasticWork + crushEnergy;
        const double scale = estimated > absorbed ? absorbed / estimated : 1.0;
        result.plastic = plasticWork * scale;
        result.barrier = crushEnergy * scale;
        result.damping = absorbed - result.plastic - result.barrier;
        return result;
    }

    void release(std::span<const std::uint32_t> triangles) override {
        StructuralSolver::release(triangles);
        for (Constraint& c : constraints) {
            if (c.broken || c.triangle[0] == ~0u)
                continue;
            bool held = false;
            for (const std::uint32_t triangle : c.triangle)
                held = held || (triangle != ~0u && failure[triangle] == never);
            if (!held) {
                c.broken = true;
                c.force = 0;
            }
        }
    }

    void nodalFields(std::span<float> plasticStrain, std::span<float> stress) const override {
        std::ranges::fill(plasticStrain, 0.0f);
        std::ranges::fill(stress, 0.0f);
        for (const Constraint& c : constraints)
            for (const std::uint32_t node : {c.a, c.b}) {
                plasticStrain[node] += static_cast<float>(c.worked / c.initial) / static_cast<float>(count[node]);
                stress[node] += static_cast<float>(std::abs(c.force) / c.section) / static_cast<float>(count[node]);
            }
    }

private:
    [[nodiscard]] double kinetic() const {
        double sum = 0;
        for (std::size_t i = 0; i < x.size(); ++i)
            sum += 0.5 * mass[i] * lengthSquared(v[i]);
        return sum;
    }

    /// Moves the nodes out of the ground and of the obstacle, and reports the force that took.
    void project() {
        obstacleReaction = {};
        rigidlyHeld = 0;
        const double inverse = 1.0 / (dt * dt);
        const auto slide = [&](std::size_t i, const Vec3& normal, double depth, double coefficient) {
            // Coulomb friction on the motion of this step along the surface.
            const Vec3 motion = x[i] - previous[i];
            const Vec3 tangential = motion - normal * dot(motion, normal);
            const double travel = length(tangential);
            if (travel > 1e-12)
                x[i] -= tangential * std::min(1.0, coefficient * depth / travel);
        };
        for (std::size_t i = 0; i < x.size(); ++i) {
            if (options.ground && x[i].z < 0) {
                const double depth = -x[i].z;
                x[i].z = 0;
                slide(i, {0, 0, 1}, depth, 0.1);
            }
            if (!options.obstacle)
                continue;
            const Obstacle& obstacle = *options.obstacle;
            if (obstacle.kind == ObstacleKind::deformableBarrier) {
                const double depth = obstacle.depthBehindFace(x[i]);
                const auto cell = depth > 0 && depth < obstacle.crushDepth + 0.02 ? obstacle.faceCell(x[i]) : std::nullopt;
                if (!cell) {
                    throughFace[i] = 0;
                } else {
                    const double penetration = depth - static_cast<double>(crush[*cell]);
                    if (!throughFace[i] && penetration < 0.02)
                        throughFace[i] = 1;
                    if (penetration <= 0)
                        continue;
                    if (!throughFace[i]) {
                        // A node that came in through a side of the barrier goes out the same way.
                        const auto [inset, side] = obstacle.sideInset(x[i]);
                        const double moved = std::min(inset, 0.002);
                        x[i] += side * moved;
                        obstacleReaction += side * (mass[i] * moved * inverse);
                        continue;
                    }
                    // The force that would hold the node on the face, against the plateau force of its share of a cell.
                    const double needed = mass[i] * penetration * inverse;
                    const double capacity = obstacle.crushStrength * obstacle.cellArea() * 0.25;
                    const double compacted = 0.85 * obstacle.crushDepth;
                    double held = penetration;
                    if (needed > capacity && crush[*cell] < compacted) {
                        const double advance = std::min(penetration * (1 - capacity / needed), compacted - static_cast<double>(crush[*cell]));
                        crush[*cell] += static_cast<float>(advance);
                        crushEnergy += capacity * advance;
                        held = penetration - advance;
                    }
                    const Vec3 face = obstacle.faceNormal();
                    x[i] += face * held;
                    obstacleReaction += face * (mass[i] * held * inverse);
                    slide(i, face, held, options.friction);
                    continue;
                }
            }
            const auto [distance, normal] = obstacle.distance(x[i]);
            if (distance < 0) {
                x[i] -= normal * distance;
                obstacleReaction += normal * (mass[i] * -distance * inverse);
                rigidlyHeld += mass[i] * std::abs(normal.x);
                slide(i, normal, -distance, options.friction);
            }
        }
    }

    SolverOptions options;
    std::vector<Vec3> reference, previous;
    std::vector<Constraint> constraints;
    std::vector<std::uint32_t> count;
    std::vector<std::uint8_t> throughFace;
    double elastic = 0, plasticWork = 0, crushEnergy = 0;
    double initialKinetic = -1;
};

}  // namespace

std::unique_ptr<StructuralSolver> makePositionBasedSolver(const Mesh& mesh, const SolverOptions& options) {
    return std::make_unique<PositionBasedSolver>(mesh, options);
}

}  // namespace impactsim::physics
