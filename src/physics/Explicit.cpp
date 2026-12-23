// SPDX-License-Identifier: Apache-2.0
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim::physics {

std::vector<Edge> buildEdges(const Mesh& mesh) {
    std::vector<Edge> edges;
    std::unordered_map<std::uint64_t, std::uint32_t> index;
    index.reserve(mesh.triangles.size() * 2);
    for (std::uint32_t t = 0; t < mesh.triangles.size(); ++t) {
        const auto& n = mesh.triangles[t].nodes;
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t a = std::min(n[k], n[(k + 1) % 3]), b = std::max(n[k], n[(k + 1) % 3]);
            const std::uint64_t key = (std::uint64_t{a} << 32) | b;
            const auto [it, inserted] = index.try_emplace(key, static_cast<std::uint32_t>(edges.size()));
            if (inserted)
                edges.push_back({a, b, {}, {}, 0});
            Edge& edge = edges[it->second];
            if (edge.count < 2) {
                edge.triangle[edge.count] = t;
                edge.opposite[edge.count] = n[(k + 2) % 3];
            }
            ++edge.count;
        }
    }
    return edges;
}

MassPlan stableMasses(const Mesh& mesh, std::span<const double> required) {
    MassPlan plan;
    plan.mass = mesh.lumpedMasses();
    const std::size_t n = plan.mass.size();
    std::vector<double> movable(n, 0.0);
    double pool = 0, demand = 0, total = 0;
    for (std::size_t i = 0; i < n; ++i) {
        total += plan.mass[i];
        if (!(mesh.flags[i] & (nodeInternal | nodeWheel)))
            movable[i] = mesh.addedMass[i];
        pool += movable[i];
        demand += std::max(0.0, required[i] - (plan.mass[i] - movable[i]));
    }
    if (demand > pool) {
        plan.moved = 2.0;
        return plan;
    }
    double moved = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double fixed = plan.mass[i] - movable[i];
        const double need = std::max(0.0, required[i] - fixed);
        const double share = pool > 0 ? movable[i] / pool * (pool - demand) : 0.0;
        const double result = fixed + need + share;
        moved += std::abs(result - plan.mass[i]);
        plan.mass[i] = result;
    }
    plan.moved = total > 0 ? 0.5 * moved / total : 0.0;
    return plan;
}

EdgeSection edgeSection(const Mesh& mesh, const Edge& edge) {
    EdgeSection result;
    const double l = length(mesh.nodes[edge.b] - mesh.nodes[edge.a]);
    double yieldStress = 0, hardening = 0, weight = 0;
    bool ductile = false;
    for (std::uint32_t k = 0; k < std::min<std::uint32_t>(edge.count, 2); ++k) {
        const Triangle& triangle = mesh.triangles[edge.triangle[k]];
        const Part& part = mesh.parts[triangle.part];
        const Material& material = mesh.materials[part.material];
        const Vec3& p = mesh.nodes[triangle.nodes[0]];
        const double area = 0.5 * length(cross(mesh.nodes[triangle.nodes[1]] - p, mesh.nodes[triangle.nodes[2]] - p));
        // A third of each triangle is carried by each of its edges.
        const double section = 0.75 * part.thickness * area / l;
        result.section += section;
        result.stiffness += material.young * section / l;
        yieldStress += material.yieldStress * section;
        hardening += material.hardeningModulus * section;
        weight += section;
        // Glass breaks; the edge it shares with its frame is the frame's, and stays.
        if (material.brittle)
            result.failure = std::min(result.failure, material.failureStrain);
        else
            ductile = true;
    }
    result.brittle = !ductile && result.failure < 1e29;
    if (!result.brittle)
        result.failure = 1e30;
    result.yield = yieldStress;
    result.hardening = weight > 0 ? hardening / l : 0.0;
    return result;
}

BarEnergies applyBars(std::span<Bar> bars, std::span<const Vec3> x, std::span<const Vec3> v, std::span<Vec3> f, double dt, double now,
                      std::span<float> triangleFailure) {
    BarEnergies energies;
    for (Bar& bar : bars) {
        if (bar.broken)
            continue;
        const Vec3 d = x[bar.b] - x[bar.a];
        const double l = length(d);
        if (l < 1e-9)
            continue;
        const Vec3 direction = d / l;
        const double elongation = l - bar.rest;
        if (elongation > bar.failure * bar.rest) {
            bar.broken = true;
            bar.force = 0;
            for (const std::uint32_t triangle : bar.triangle)
                if (triangle != ~0u && triangleFailure[triangle] == never)
                    triangleFailure[triangle] = static_cast<float>(now);
            continue;
        }
        double force = bar.stiffness * (elongation - bar.plastic);
        const double limit = bar.yield + bar.hardening * bar.worked;
        if (std::abs(force) > limit) {
            // Return to the yield surface: the excess becomes plastic elongation.
            const double sign = force > 0 ? 1.0 : -1.0;
            const double flow = (std::abs(force) - limit) / (bar.stiffness + bar.hardening);
            bar.plastic += sign * flow;
            bar.worked += flow;
            const double returned = limit + bar.hardening * flow;
            energies.plasticWork += 0.5 * (force * force - returned * returned) / bar.stiffness;
            force = sign * returned;
        }
        bar.force = force;
        energies.elastic += 0.5 * force * force / bar.stiffness;
        const double rate = dot(v[bar.b] - v[bar.a], direction);
        const double damping = bar.damper * rate;
        energies.dampingWork += damping * rate * dt;
        const Vec3 pull = direction * (force + damping);
        f[bar.a] += pull;
        f[bar.b] -= pull;
    }
    return energies;
}

void releaseBars(std::span<Bar> bars, std::span<const float> triangleFailure) {
    for (Bar& bar : bars) {
        if (bar.broken || bar.triangle[0] == ~0u)
            continue;
        bool held = false;
        for (const std::uint32_t triangle : bar.triangle)
            held = held || (triangle != ~0u && triangleFailure[triangle] == never);
        if (!held) {
            bar.broken = true;
            bar.force = 0;
        }
    }
}

// -------------------------------------------------------------------------------------------------------------- contact

Contact::Contact(const Mesh& mesh, const SolverOptions& solverOptions, std::span<const double> mass, double dt)
    : options(solverOptions), reference(mesh.nodes), nodeMass(mass.begin(), mass.end()), radius(0.3 * solverOptions.meshSize) {
    stiffness.resize(mass.size());
    touching.assign(mass.size(), 0);
    throughFace.assign(mass.size(), 0);
    for (std::size_t i = 0; i < mass.size(); ++i)
        stiffness[i] = 0.1 * mass[i] / (dt * dt);
    if (options.obstacle)
        obstacleReach = length(options.obstacle->halfExtent) + options.obstacle->crushDepth + options.obstacle->radius + 0.05;
    if (options.obstacle && options.obstacle->kind == ObstacleKind::deformableBarrier) {
        const std::size_t cells = std::size_t{options.obstacle->gridY} * options.obstacle->gridZ;
        crush.assign(cells, 0.0f);
        cellDepth.assign(cells, 0.0);
        cellCount.assign(cells, 0);
    }
}

void Contact::findPairs(std::span<const Vec3> x) {
    // Nodes are sorted by the cell of a grid as wide as the search distance; neighbours are in the 27 cells around.
    const double reach = 1.35 * radius;
    const double inverse = 1.0 / reach;
    struct Entry {
        std::int64_t key;
        std::uint32_t node;
    };
    const auto cellOf = [&](const Vec3& p) {
        return std::array<std::int64_t, 3>{static_cast<std::int64_t>(std::floor(p.x * inverse)), static_cast<std::int64_t>(std::floor(p.y * inverse)),
                                           static_cast<std::int64_t>(std::floor(p.z * inverse))};
    };
    const auto keyOf = [](const std::array<std::int64_t, 3>& c) { return (c[0] + 4096) * 67108864 + (c[1] + 4096) * 8192 + (c[2] + 4096); };
    std::vector<Entry> entries(x.size());
    for (std::uint32_t i = 0; i < x.size(); ++i)
        entries[i] = {keyOf(cellOf(x[i])), i};
    std::ranges::sort(entries, {}, &Entry::key);
    pairs.clear();
    for (std::uint32_t i = 0; i < x.size(); ++i) {
        const auto cell = cellOf(x[i]);
        for (std::int64_t dx = -1; dx <= 1; ++dx)
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                // The three cells along Z are contiguous keys.
                const std::int64_t low = keyOf({cell[0] + dx, cell[1] + dy, cell[2] - 1});
                auto it = std::ranges::lower_bound(entries, low, {}, &Entry::key);
                for (; it != entries.end() && it->key <= low + 2; ++it) {
                    const std::uint32_t j = it->node;
                    if (j <= i || lengthSquared(x[j] - x[i]) > reach * reach)
                        continue;
                    const double threshold = std::min(radius, 0.8 * length(reference[j] - reference[i]));
                    if (threshold < 1e-4)
                        continue;
                    const double reduced = nodeMass[i] * nodeMass[j] / (nodeMass[i] + nodeMass[j]);
                    pairs.push_back({i, j, threshold, stiffness[i] / nodeMass[i] * reduced});
                }
            }
    }
}

void Contact::apply(std::span<const Vec3> x, std::span<const Vec3> v, std::span<Vec3> f, double dt) {
    obstacleReaction = {};
    storedEnergy = 0;
    const auto friction = [&](std::size_t i, const Vec3& normal, double normalForce, double coefficient) {
        const Vec3 tangential = v[i] - normal * dot(v[i], normal);
        const double speed = length(tangential);
        if (speed < 1e-9)
            return Vec3{};
        const Vec3 force = tangential * (-coefficient * normalForce / std::max(speed, 0.2));
        dissipatedEnergy += -dot(force, v[i]) * dt;
        return force;
    };

    if (options.ground)
        for (std::size_t i = 0; i < x.size(); ++i)
            if (x[i].z < 0) {
                const double force = stiffness[i] * -x[i].z;
                storedEnergy += 0.5 * force * -x[i].z;
                f[i] += Vec3{0, 0, force} + friction(i, {0, 0, 1}, force, 0.1);
            }

    if (options.obstacle) {
        const Obstacle& obstacle = *options.obstacle;
        const bool deformable = obstacle.kind == ObstacleKind::deformableBarrier;
        if (deformable) {
            std::ranges::fill(cellCount, 0u);
            cellNodes.clear();
        }
        const Vec3 face = obstacle.faceNormal();
        for (std::size_t i = 0; i < x.size(); ++i) {
            // Most nodes are far from the obstacle: a sphere around it sorts them out cheaply.
            if (lengthSquared(x[i] - obstacle.centre) > obstacleReach * obstacleReach)
                continue;
            if (deformable) {
                const double depth = obstacle.depthBehindFace(x[i]);
                const auto cell = depth > 0 && depth < obstacle.crushDepth + 0.02 ? obstacle.faceCell(x[i]) : std::nullopt;
                if (!cell) {
                    throughFace[i] = 0;
                } else {
                    const double penetration = depth - static_cast<double>(crush[*cell]);
                    // A node is followed from the moment it reaches the face. One found deep in the honeycomb without
                    // having come through the face came in through a side of the barrier, and is pushed out that way with
                    // a bounded force; pushing it back to the face would throw it.
                    if (!throughFace[i] && penetration < entryDepth)
                        throughFace[i] = 1;
                    if (penetration <= 0)
                        continue;
                    if (!throughFace[i]) {
                        const auto [inset, side] = obstacle.sideInset(x[i]);
                        const double held = std::min(inset, sideDepth);
                        const double force = stiffness[i] * held;
                        storedEnergy += 0.5 * force * held;
                        const Vec3 total = side * force + friction(i, side, force, options.friction);
                        f[i] += total;
                        obstacleReaction += total;
                        continue;
                    }
                    // Honeycomb: handled cell by cell below.
                    cellNodes.emplace_back(*cell, static_cast<std::uint32_t>(i));
                    ++cellCount[*cell];
                    continue;
                }
            }
            const auto [distance, normal] = obstacle.distance(x[i]);
            if (distance < 0) {
                const double force = stiffness[i] * -distance;
                storedEnergy += 0.5 * force * -distance;
                const Vec3 total = normal * force + friction(i, normal, force, options.friction);
                f[i] += total;
                obstacleReaction += total;
            }
        }
        if (deformable) {
            // A cell resists with its plateau pressure at most, shared by the nodes pressing on it. Beyond, it crushes until
            // the deepest node is held by its share, up to the depth where the honeycomb is compacted and as rigid as the
            // block behind it.
            const double capacity = obstacle.crushStrength * obstacle.cellArea();
            const double compacted = 0.85 * obstacle.crushDepth;
            std::ranges::fill(cellDepth, 0.0);
            for (const auto& [cell, node] : cellNodes) {
                const double share = capacity / static_cast<double>(cellCount[cell]);
                cellDepth[cell] = std::max(cellDepth[cell], obstacle.depthBehindFace(x[node]) - share / stiffness[node]);
            }
            for (std::size_t cell = 0; cell < crush.size(); ++cell)
                if (cellCount[cell] > 0) {
                    const double target = std::min(compacted, cellDepth[cell]);
                    if (target > crush[cell]) {
                        crushEnergy += capacity * (target - static_cast<double>(crush[cell]));
                        crush[cell] = static_cast<float>(target);
                    }
                }
            for (const auto& [cell, node] : cellNodes) {
                const double penetration = obstacle.depthBehindFace(x[node]) - static_cast<double>(crush[cell]);
                if (penetration <= 0)
                    continue;
                const double force = stiffness[node] * penetration;
                storedEnergy += 0.5 * force * penetration;
                const Vec3 total = face * force + friction(node, face, force, options.friction);
                f[node] += total;
                obstacleReaction += total;
            }
        }
    }

    if (options.selfContact) {
        if (++stepsSincePairs >= 8) {
            findPairs(x);
            stepsSincePairs = 0;
        }
        // In a crushed zone a node touches many others at once. The stiffness of its contacts together must stay within
        // what the time step can integrate, so each is divided by the number its busiest node carries beyond a few.
        std::ranges::fill(touching, std::uint16_t{0});
        active.clear();
        for (const Pair& pair : pairs) {
            const double distanceSquared = lengthSquared(x[pair.b] - x[pair.a]);
            if (distanceSquared >= pair.threshold * pair.threshold || distanceSquared < 1e-16)
                continue;
            active.push_back(&pair);
            ++touching[pair.a];
            ++touching[pair.b];
        }
        for (const Pair* pair : active) {
            const Vec3 d = x[pair->b] - x[pair->a];
            const double distance = length(d);
            const double penetration = pair->threshold - distance;
            const double stiffnessNow = pair->stiffness * std::min(1.0, 3.0 / static_cast<double>(std::max(touching[pair->a], touching[pair->b])));
            const Vec3 push = d * (stiffnessNow * penetration / distance);
            storedEnergy += 0.5 * stiffnessNow * penetration * penetration;
            f[pair->a] -= push;
            f[pair->b] += push;
        }
    }
}

// ------------------------------------------------------------------------------------------------- explicit integration

ExplicitSolver::ExplicitSolver(const Mesh& mesh, const SolverOptions& solverOptions) : options(solverOptions) {
    x = mesh.nodes;
    x0 = mesh.nodes;
    v.assign(x.size(), Vec3{});
    f.assign(x.size(), Vec3{});
    internalBefore.assign(x.size(), Vec3{});
    contactBefore.assign(x.size(), Vec3{});
    failure.assign(mesh.triangles.size(), never);
}

void ExplicitSolver::initialise(const Mesh& mesh, std::span<const double> nodalStiffness) {
    // The time step asked for, or one suited to the mesh size; then nodal masses that make it stable. When the body does not
    // carry enough non-structural mass to move, the step is shortened.
    constexpr double safety = 0.8;
    dt = options.timeStep > 0 ? options.timeStep : 1.5e-5 * options.meshSize / 0.10;
    std::vector<double> required(nodalStiffness.size());
    for (int attempt = 0; attempt < 40; ++attempt) {
        for (std::size_t i = 0; i < required.size(); ++i)
            required[i] = nodalStiffness[i] * (dt / safety) * (dt / safety);
        MassPlan plan = stableMasses(mesh, required);
        if (plan.moved <= 0.30 || attempt == 39) {
            mass = std::move(plan.mass);
            massMoved = std::min(plan.moved, 1.0);
            break;
        }
        dt *= 0.85;
    }
    contact = std::make_unique<Contact>(mesh, options, mass, dt);
    crush.assign(contact->barrierCrush().begin(), contact->barrierCrush().end());
}

void ExplicitSolver::step() {
    std::ranges::fill(f, Vec3{});
    energy.elastic = internalForces();
    // The work of the forces is integrated along the motion with the trapezoidal rule, as explicit codes do: what the
    // structure absorbed is then known whatever the constitutive update did, and the energy balance measures the
    // integration itself. The last displacement is v dt, since x advanced by it.
    double work = 0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        work += dot(internalBefore[i] + f[i], v[i]);
        internalBefore[i] = f[i];
    }
    internalWork -= 0.5 * work * dt;
    contact->apply(x, v, f, dt);
    work = 0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        const Vec3 contactForce = f[i] - internalBefore[i];
        work += dot(contactBefore[i] + contactForce, v[i]);
        contactBefore[i] = contactForce;
    }
    contactWork -= 0.5 * work * dt;
    const Vec3 gravity = options.gravity ? Vec3{0, 0, -standardGravity} : Vec3{};
    double framePower = 0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        // The inertial force of the frame works along the mean velocity of the step.
        const Vec3 before = v[i];
        v[i] += (f[i] / mass[i] + gravity + frameAcceleration) * dt;
        x[i] += v[i] * dt;
        framePower += 0.5 * mass[i] * dot(frameAcceleration, before + v[i]);
    }
    frameWork += framePower * dt;
    now += dt;
    obstacleReaction = contact->reaction();
    const auto barrier = contact->barrierCrush();
    std::ranges::copy(barrier, crush.begin());
}

Energies ExplicitSolver::energies() const {
    Energies result = energy;
    result.kinetic = 0;
    result.external = 0;
    result.frame = frameWork;
    for (std::size_t i = 0; i < x.size(); ++i) {
        result.kinetic += 0.5 * mass[i] * lengthSquared(v[i]);
        if (options.gravity)
            result.external += mass[i] * -standardGravity * (x[i].z - x0[i].z);
    }
    // Plastic work is what the structure absorbed and neither stores nor lost to its dampers.
    result.plastic = internalWork - result.elastic - result.damping;
    // The barrier's share cannot exceed what the contact forces took from the motion.
    result.barrier = std::clamp(contact->barrierEnergy(), 0.0, std::max(0.0, contactWork));
    result.contact = contactWork - result.barrier;
    return result;
}

}  // namespace impactsim::physics

namespace impactsim {

std::unique_ptr<StructuralSolver> makeSolver(const Mesh& mesh, const SolverOptions& options) {
    switch (options.kind) {
    case SolverKind::finiteElement: return physics::makeFiniteElementSolver(mesh, options);
    case SolverKind::massSpring: return physics::makeMassSpringSolver(mesh, options);
    case SolverKind::positionBased: return physics::makePositionBasedSolver(mesh, options);
    case SolverKind::lumpedParameter: return physics::makeLumpedParameterSolver(mesh, options);
    }
    return physics::makeFiniteElementSolver(mesh, options);
}

}  // namespace impactsim
