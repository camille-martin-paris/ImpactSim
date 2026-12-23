// SPDX-License-Identifier: Apache-2.0
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim {

/// One vehicle of the scene: its solver and the motion of its passenger cell.
struct Body {
    std::unique_ptr<StructuralSolver> solver;
    const Mesh* mesh = nullptr;
    std::vector<std::uint32_t> cabinNodes;
    Vec3 cabinOrigin;  ///< centroid of the passenger cell before the impact
    Quat cabinRotation;
    double totalMass = 0;

    /// Centroid, mean velocity and rotation of the passenger cell, in the frame of the solver.
    struct Cabin {
        Vec3 centre, velocity;
        Quat rotation;
    };
    Cabin cabin() {
        const auto x = solver->positions();
        const auto v = solver->velocities();
        const auto mass = solver->masses();
        Cabin result;
        double total = 0;
        for (const std::uint32_t node : cabinNodes) {
            result.centre += x[node] * mass[node];
            result.velocity += v[node] * mass[node];
            total += mass[node];
        }
        result.centre /= total;
        result.velocity /= total;
        Mat3 covariance = Mat3::zero();
        for (const std::uint32_t node : cabinNodes)
            covariance = covariance + outer(x[node] - result.centre, mesh->nodes[node] - cabinOrigin) * mass[node];
        cabinRotation = extractRotation(covariance, cabinRotation, 4);
        result.rotation = cabinRotation;
        return result;
    }

    void start(const Mesh& structure, const SolverOptions& options, const Vec3& velocity) {
        mesh = &structure;
        solver = makeSolver(structure, options);
        solver->setVelocity(velocity);
        double total = 0;
        const auto mass = solver->masses();
        for (std::uint32_t node = 0; node < structure.nodes.size(); ++node) {
            totalMass += mass[node];
            if (structure.flags[node] & nodeCabin) {
                cabinNodes.push_back(node);
                cabinOrigin += structure.nodes[node] * mass[node];
                total += mass[node];
            }
        }
        cabinOrigin /= total;
    }

    /// Kinetic energy and momentum along X seen from a frame in which that of the solver moves at `frameVelocity` along X.
    [[nodiscard]] std::pair<double, double> seenFrom(double frameVelocity, const Energies& energies) const {
        const double momentum = solver->momentum().x;
        return {energies.kinetic + frameVelocity * momentum + 0.5 * totalMass * frameVelocity * frameVelocity, momentum + totalMass * frameVelocity};
    }
};

Vec3f Shard::at(double instant) const {
    constexpr double rest = 0.004;  // a shard lies flat on the ground
    const double elapsed = instant - static_cast<double>(time);
    if (elapsed <= 0)
        return position;
    const double height = static_cast<double>(position.z) - rest, rise = velocity.z;
    // The fall ends when the shard meets the ground.
    const double landing = height <= 0 ? 0.0 : (rise + std::sqrt(rise * rise + 2 * standardGravity * height)) / standardGravity;
    const double t = std::min(elapsed, landing);
    const auto ft = static_cast<float>(t);
    return {position.x + velocity.x * ft, position.y + velocity.y * ft,
            static_cast<float>(elapsed >= landing ? std::min(rest, double{position.z}) : double{position.z} + rise * t - 0.5 * standardGravity * t * t)};
}

namespace {

/// A number in [0, 1) that follows from `seed` alone.
double scatter(std::uint32_t seed) {
    seed ^= seed >> 16;
    seed *= 0x7feb352du;
    seed ^= seed >> 15;
    seed *= 0x846ca68bu;
    seed ^= seed >> 16;
    return static_cast<double>(seed) / 4294967296.0;
}

}  // namespace

struct Simulation::State {
    Scenario scenario;
    Scene scene;
    Body body;
    std::optional<Body> rival;  ///< the opponent, in its own frame
    std::unique_ptr<StructuralSolver>& solver = body.solver;
    std::vector<Frame> frames;
    Channels channels;
    std::vector<float> failure;  ///< of the triangles of both vehicles, as the solvers report it
    Glazing glazing;
    std::vector<std::vector<std::vector<std::uint32_t>>> paneNeighbours;  ///< for each triangle of a pane, those that touch it
    std::vector<std::int32_t> paneOf;  ///< the pane of each triangle, or -1

    /// The frame of a pane: the nodes its glass shares with the body, laid out in the plane of the pane.
    struct Aperture {
        std::vector<std::uint32_t> frame, nodes;  ///< nodes of the edge of the pane, and all its nodes
        std::vector<std::array<double, 3>> layout;  ///< of each frame node: two coordinates in the plane and its height above it
        std::array<double, 3> metric{};             ///< inverse of the sum of the squares of the layout
        Vec3 centre;
        double reach = 0;       ///< largest distance of a frame node from the centre, m
        double strain = 0;      ///< what the glass takes in its plane
        double curvature = 0;   ///< 1/m, what it takes in bending
    };
    std::vector<Aperture> apertures;

    void prepareGlazing() {
        const Mesh& mesh = scene.vehicle.mesh;
        glazing.panes = scene.vehicle.panes;
        if (scene.opponent)
            for (Pane pane : scene.opponent->vehicle.panes) {
                for (std::uint32_t& triangle : pane.triangles)
                    triangle += scene.opponent->firstTriangle;
                glazing.panes.push_back(std::move(pane));
            }
        glazing.broken.assign(glazing.panes.size(), physics::never);
        glazing.cracked.assign(mesh.triangles.size(), physics::never);
        glazing.gone.assign(mesh.triangles.size(), physics::never);
        failure.assign(mesh.triangles.size(), physics::never);
        paneOf.assign(mesh.triangles.size(), -1);
        for (std::size_t p = 0; p < glazing.panes.size(); ++p) {
            const Pane& pane = glazing.panes[p];
            std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> around;
            for (std::uint32_t i = 0; i < pane.triangles.size(); ++i) {
                paneOf[pane.triangles[i]] = static_cast<std::int32_t>(p);
                for (const std::uint32_t node : mesh.triangles[pane.triangles[i]].nodes)
                    around[node].push_back(i);
            }
            apertures.push_back(apertureOf(pane, around));
            std::vector<std::vector<std::uint32_t>>& neighbours = paneNeighbours.emplace_back(pane.triangles.size());
            for (std::uint32_t i = 0; i < pane.triangles.size(); ++i)
                for (const std::uint32_t node : mesh.triangles[pane.triangles[i]].nodes)
                    for (const std::uint32_t other : around[node])
                        if (other != i && std::ranges::find(neighbours[i], other) == neighbours[i].end())
                            neighbours[i].push_back(other);
        }
    }

    [[nodiscard]] Aperture apertureOf(const Pane& pane, const std::unordered_map<std::uint32_t, std::vector<std::uint32_t>>& around) const {
        const Mesh& mesh = scene.vehicle.mesh;
        Aperture aperture;
        std::unordered_set<std::uint32_t> shared;
        for (std::uint32_t t = 0; t < mesh.triangles.size(); ++t)
            if (mesh.parts[mesh.triangles[t].part].kind != PartKind::glass)
                for (const std::uint32_t node : mesh.triangles[t].nodes)
                    if (around.contains(node))
                        shared.insert(node);
        Vec3 normal;
        for (const std::uint32_t t : pane.triangles) {
            const auto& n = mesh.triangles[t].nodes;
            normal += cross(mesh.nodes[n[1]] - mesh.nodes[n[0]], mesh.nodes[n[2]] - mesh.nodes[n[0]]);
        }
        normal = normalized(normal, Vec3{0, 0, 1});
        for (const auto& [node, triangles] : around) {
            aperture.nodes.push_back(node);
            if (shared.contains(node))
                aperture.frame.push_back(node);
        }
        std::ranges::sort(aperture.nodes);
        std::ranges::sort(aperture.frame);
        if (aperture.frame.size() < 4)
            return aperture;
        for (const std::uint32_t node : aperture.frame)
            aperture.centre += mesh.nodes[node] / static_cast<double>(aperture.frame.size());
        const Vec3 u = normalized(cross(normal, std::abs(normal.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0})), w = cross(normal, u);
        double uu = 0, uw = 0, ww = 0;
        for (const std::uint32_t node : aperture.frame) {
            const Vec3 d = mesh.nodes[node] - aperture.centre;
            const std::array<double, 3> at{dot(d, u), dot(d, w), dot(d, normal)};
            aperture.layout.push_back(at);
            uu += at[0] * at[0];
            uw += at[0] * at[1];
            ww += at[1] * at[1];
            aperture.reach = std::max(aperture.reach, std::hypot(at[0], at[1]));
        }
        const double determinant = uu * ww - uw * uw;
        if (determinant < 1e-12) {
            aperture.frame.clear();
            return aperture;
        }
        aperture.metric = {ww / determinant, -uw / determinant, uu / determinant};
        const Part& part = mesh.parts[mesh.triangles[pane.triangles.front()].part];
        const Material& material = mesh.materials[part.material];
        aperture.strain = material.failureStrain;
        // A sheet bent to this curvature has its strength at its surface.
        aperture.curvature = 2 * material.yieldStress / (material.young * part.thickness);
        return aperture;
    }

    /// What breaks a pane that the structure did not break element by element: the obstacle reaching the glass, or its frame
    /// strained or warped beyond what a sheet of glass follows. True when the pane breaks at this frame.
    [[nodiscard]] bool apertureBreaks(std::size_t p, const Frame& frame) const {
        const Aperture& aperture = apertures[p];
        const bool theirs = rival && !aperture.nodes.empty() && aperture.nodes.front() >= scene.opponent->firstNode;
        const Obstacle& obstacle = theirs ? scene.opponent->obstacle : scene.obstacle;
        const auto positions = (theirs ? *rival->solver : *solver).positions();
        const std::uint32_t first = theirs ? scene.opponent->firstNode : 0;
        for (const std::uint32_t node : aperture.nodes)
            if (node - first < positions.size() && obstacle.envelopeDistance(positions[node - first]) < 0.004)
                return true;
        if (aperture.frame.empty())
            return false;
        // The affine motion that best carries the frame from its layout to where it is now.
        Vec3 centre;
        for (const std::uint32_t node : aperture.frame)
            centre += Vec3(frame.positions[node]) / static_cast<double>(aperture.frame.size());
        Vec3 a, b;
        for (std::size_t i = 0; i < aperture.frame.size(); ++i) {
            const Vec3 d = Vec3(frame.positions[aperture.frame[i]]) - centre;
            a += d * aperture.layout[i][0];
            b += d * aperture.layout[i][1];
        }
        const Vec3 f1 = a * aperture.metric[0] + b * aperture.metric[1], f2 = a * aperture.metric[1] + b * aperture.metric[2];
        const double e11 = 0.5 * (dot(f1, f1) - 1), e22 = 0.5 * (dot(f2, f2) - 1), e12 = 0.5 * dot(f1, f2);
        const double mean = 0.5 * (e11 + e22), radius = std::sqrt(0.25 * (e11 - e22) * (e11 - e22) + e12 * e12);
        if (std::max(std::abs(mean + radius), std::abs(mean - radius)) > aperture.strain)
            return true;
        // What is left is the warp of the frame out of its plane: the sag of a sheet bent to its limit over this reach.
        const Vec3 normal = normalized(cross(f1, f2), Vec3{0, 0, 1});
        double warp = 0;
        for (std::size_t i = 0; i < aperture.frame.size(); ++i) {
            const Vec3 rest = centre + f1 * aperture.layout[i][0] + f2 * aperture.layout[i][1] + normal * aperture.layout[i][2];
            warp = std::max(warp, std::abs(dot(Vec3(frame.positions[aperture.frame[i]]) - rest, normal)));
        }
        return warp > 0.5 * aperture.curvature * aperture.reach * aperture.reach;
    }

    /// Velocity of a node of the mesh of the scene, in the world.
    [[nodiscard]] Vec3 nodeVelocity(std::uint32_t node) const {
        const Vec3 frameVelocity{planeVelocity, 0, 0};
        if (rival && node >= scene.opponent->firstNode)
            return scene.opponent->turned(rival->solver->velocities()[node - scene.opponent->firstNode]) + frameVelocity;
        return solver->velocities()[node] + frameVelocity;
    }

    /// A pane of tempered glass leaves its frame as shards, which keep the velocity the glass had and a little of the energy
    /// that toughening had stored in it.
    void shatter(std::size_t p, double time, const Frame& frame, const Frame* before = nullptr) {
        const Mesh& mesh = scene.vehicle.mesh;
        const Pane& pane = glazing.panes[p];
        constexpr double shardArea = 0.0007;  // m2: pieces drawn larger than the dice of a real pane, to be seen
        for (const std::uint32_t t : pane.triangles) {
            glazing.cracked[t] = std::min(glazing.cracked[t], static_cast<float>(time));
            glazing.gone[t] = std::min(glazing.gone[t], static_cast<float>(time));
            const auto& n = mesh.triangles[t].nodes;
            const Vec3 a(frame.positions[n[0]]), b(frame.positions[n[1]]), c(frame.positions[n[2]]);
            const Vec3 normal = cross(b - a, c - a);
            const double area = 0.5 * length(normal);
            // The velocity of the glass: that of the structure now, or between two frames for a pane that broke in the past.
            const auto velocity = [&](std::uint32_t node) {
                return before ? Vec3(frame.positions[node] - before->positions[node]) / std::max(1e-6, frame.time - before->time) : nodeVelocity(node);
            };
            const Vec3 va = velocity(n[0]), vb = velocity(n[1]), vc = velocity(n[2]);
            const auto pieces = static_cast<std::uint32_t>(std::clamp(area / shardArea, 1.0, 60.0));
            for (std::uint32_t k = 0; k < pieces; ++k) {
                const std::uint32_t seed = t * 2654435761u + k * 40503u + 17u;
                double u = scatter(seed), w = scatter(seed + 1);
                if (u + w > 1) {
                    u = 1 - u;
                    w = 1 - w;
                }
                const Vec3 direction = normalized(Vec3{scatter(seed + 2) - 0.5, scatter(seed + 3) - 0.5, scatter(seed + 4) - 0.5}, Vec3{0, 0, 1});
                Shard shard;
                shard.position = Vec3f(a + (b - a) * u + (c - a) * w);
                shard.velocity = Vec3f(va + (vb - va) * u + (vc - va) * w + direction * (0.4 + 1.6 * scatter(seed + 5)));
                shard.time = static_cast<float>(time);
                shard.size = static_cast<float>(0.018 + 0.020 * scatter(seed + 6));
                shard.seed = seed;
                shard.pane = static_cast<std::uint32_t>(p);
                glazing.shards.push_back(shard);
            }
        }
        // The structure no longer has the pane, unless it is already computed.
        if (before)
            return;
        const bool theirs = rival && !pane.triangles.empty() && pane.triangles.front() >= scene.opponent->firstTriangle;
        std::vector<std::uint32_t> local = pane.triangles;
        if (theirs)
            for (std::uint32_t& triangle : local)
                triangle -= scene.opponent->firstTriangle;
        (theirs ? *rival->solver : *solver).release(local);
    }

    void strike(std::size_t p, double time, const Vec3& where, bool through) {
        if (p >= glazing.panes.size() || frames.empty())
            return;
        const Mesh& mesh = scene.vehicle.mesh;
        const Pane& pane = glazing.panes[p];
        const auto index = std::min(frames.size() - 1, static_cast<std::size_t>(std::max(0.0, std::ceil(time / frameInterval - 1e-9))));
        const Frame& frame = frames[index];
        const auto at = static_cast<float>(time);
        if (!pane.laminated) {
            if (glazing.broken[p] <= at)
                return;
            // The shards of a pane that the structure broke later are not those of this break.
            std::erase_if(glazing.shards, [&](const Shard& shard) { return shard.pane == p; });
            for (const std::uint32_t t : pane.triangles)
                glazing.cracked[t] = glazing.gone[t] = physics::never;
            glazing.broken[p] = at;
            shatter(p, time, frame, index > 0 ? &frames[index - 1] : &frame);
            return;
        }
        // Laminated glass stars around the point: the cracks leave it at a few hundred metres per second. Torn, it opens.
        glazing.broken[p] = std::min(glazing.broken[p], at);
        constexpr double star = 0.32, hole = 0.20, speed = 300.0;
        for (const std::uint32_t t : pane.triangles) {
            const auto& n = mesh.triangles[t].nodes;
            const Vec3 centroid = (Vec3(frame.positions[n[0]]) + Vec3(frame.positions[n[1]]) + Vec3(frame.positions[n[2]])) / 3.0;
            const double distance = length(centroid - where);
            if (distance < star)
                glazing.cracked[t] = std::min(glazing.cracked[t], static_cast<float>(time + distance / speed));
            if (through && distance < hole)
                glazing.gone[t] = std::min(glazing.gone[t], at);
        }
    }

    /// Follows the glazing up to `frame`: what the structure broke of it since the last frame, and how the cracks run.
    void updateGlazing(const Frame& frame) {
        const Mesh& mesh = scene.vehicle.mesh;
        const auto here = solver->triangleFailure();
        std::ranges::copy(here, failure.begin());
        if (rival)
            std::ranges::copy(rival->solver->triangleFailure(), failure.begin() + static_cast<std::ptrdiff_t>(here.size()));
        const auto time = static_cast<float>(frame.time);
        for (std::size_t p = 0; p < glazing.panes.size(); ++p) {
            const Pane& pane = glazing.panes[p];
            float first = physics::never;
            for (const std::uint32_t t : pane.triangles)
                first = std::min(first, failure[t]);
            if (first == physics::never && glazing.broken[p] == physics::never && !apertureBreaks(p, frame))
                continue;
            const bool fresh = glazing.broken[p] == physics::never;
            if (fresh)
                glazing.broken[p] = std::min(first, time);
            if (!pane.laminated) {
                if (fresh)
                    shatter(p, glazing.broken[p], frame);
                continue;
            }
            if (fresh && first == physics::never) {
                // The frame broke the glass: the cracks start from where the glass is strained the most.
                std::uint32_t worst = pane.triangles.front();
                float most = -1;
                for (const std::uint32_t t : pane.triangles) {
                    const auto& n = mesh.triangles[t].nodes;
                    float strain = 0;
                    for (std::size_t k = 0; k < 3; ++k) {
                        const float rest = static_cast<float>(length(mesh.nodes[n[(k + 1) % 3]] - mesh.nodes[n[k]]));
                        strain = std::max(strain, std::abs(length(frame.positions[n[(k + 1) % 3]] - frame.positions[n[k]]) / rest - 1));
                    }
                    if (strain > most) {
                        most = strain;
                        worst = t;
                    }
                }
                glazing.cracked[worst] = time;
            }
            // Laminated glass: what the structure broke is cracked, and stays on its interlayer. From there the cracks run
            // into the neighbouring glass that is strained, a ring of elements at each frame.
            const float limit = 0.15f * static_cast<float>(mesh.materials[mesh.parts[mesh.triangles[pane.triangles.front()].part].material].failureStrain);
            const auto strained = [&](std::uint32_t t) {
                const auto& n = mesh.triangles[t].nodes;
                float most = 0;
                for (std::size_t k = 0; k < 3; ++k) {
                    const float rest = static_cast<float>(length(mesh.nodes[n[(k + 1) % 3]] - mesh.nodes[n[k]]));
                    most = std::max(most, std::abs(length(frame.positions[n[(k + 1) % 3]] - frame.positions[n[k]]) / rest - 1));
                }
                return most > limit;
            };
            std::vector<std::uint32_t> reached;
            for (std::uint32_t i = 0; i < pane.triangles.size(); ++i) {
                const std::uint32_t t = pane.triangles[i];
                if (glazing.cracked[t] != physics::never)
                    continue;
                if (failure[t] != physics::never) {
                    glazing.cracked[t] = failure[t];
                    continue;
                }
                for (const std::uint32_t other : paneNeighbours[p][i])
                    if (glazing.cracked[pane.triangles[other]] < time && strained(t)) {
                        reached.push_back(t);
                        break;
                    }
            }
            for (const std::uint32_t t : reached)
                glazing.cracked[t] = time;
        }
        // A ruptured element leaves the structure; cracked laminated glass does not.
        for (std::size_t t = 0; t < failure.size(); ++t)
            if (paneOf[t] < 0)
                glazing.gone[t] = failure[t];
    }
    double nextFrame = 0;
    double nextSample = 0;
    double previousVelocity = 0, previousRivalVelocity = 0;
    double previousSampleTime = 0;
    double startX = 0;
    double initialEnergy = 0;
    double worstEnergy = 0;
    double mostStructural = 0, mostContact = 0;
    double wallTime = 0;
    std::size_t steps = 0;
    bool diverged = false;

    // Two vehicles meet on a plane normal to X. Each is computed in the frame of that plane, where it sees a barrier at
    // rest; the plane is light, and moves as the difference of the two forces on it commands.
    double planeMass = 0, planeVelocity = 0, planeTravel = 0, planeAcceleration = 0;
    double initialMomentum = 0, worstMomentum = 0;
    std::vector<double> opponentApproach;  ///< travel of the opponent's passenger cell towards the plane, at each sample
    double rivalStartX = 0;

    void step() {
        if (!rival) {
            solver->step();
            ++steps;
            return;
        }
        // The plane and the two structures cover the same step with the same acceleration of the frame.
        planeVelocity += planeAcceleration * solver->timeStep();
        planeTravel += planeVelocity * solver->timeStep();
        solver->step();
        ++steps;
        StructuralSolver& other = *rival->solver;
        while (other.time() + 0.5 * other.timeStep() < solver->time())
            other.step();
        // Each vehicle pushes the plane with the reaction it gets from it. A mass that a solver holds rigidly on the plane
        // moves with it: its inertia is the plane's, and the reaction that was read with the last acceleration is first
        // rid of it.
        const double dt = solver->timeStep();
        const double heldHere = solver->heldMass(), heldThere = other.heldMass();
        const double pushHere = -solver->obstacleForce().x + heldHere * planeAcceleration - solver->obstacleImpulse().x / dt;
        const double pushThere = -other.obstacleForce().x - heldThere * planeAcceleration - other.obstacleImpulse().x / dt;
        planeAcceleration = (pushHere - pushThere) / (planeMass + heldHere + heldThere);
        solver->setFrameAcceleration({-planeAcceleration, 0, 0});
        other.setFrameAcceleration({planeAcceleration, 0, 0});
    }

    void sample() {
        const Body::Cabin c = body.cabin();
        Energies energies = solver->energies();
        const double elapsed = solver->time() - previousSampleTime;
        const double velocity = c.velocity.x + planeVelocity;
        double force = -solver->obstacleForce().x;
        double gravityWork = energies.external;
        if (rival) {
            const Body::Cabin o = rival->cabin();
            const Energies theirs = rival->solver->energies();
            const double rivalVelocity = planeVelocity - o.velocity.x;
            channels.opponentVelocity.push_back(rivalVelocity);
            channels.opponentAcceleration.push_back(elapsed > 0 ? (rivalVelocity - previousRivalVelocity) / elapsed / standardGravity : 0.0);
            channels.interfaceTravel.push_back(planeTravel);
            opponentApproach.push_back(o.centre.x - rivalStartX);
            previousRivalVelocity = rivalVelocity;
            // The force between the vehicles is the mean of the two reactions, which a massless plane would make equal.
            force = 0.5 * (force - rival->solver->obstacleForce().x);
            // Energies and momentum in the world, where the plane moves.
            const auto [kineticHere, momentumHere] = body.seenFrom(planeVelocity, energies);
            const auto [kineticThere, momentumThere] = rival->seenFrom(-planeVelocity, theirs);
            energies.kinetic = kineticHere + kineticThere + 0.5 * planeMass * planeVelocity * planeVelocity;
            energies.elastic += theirs.elastic;
            energies.plastic += theirs.plastic;
            energies.barrier += theirs.barrier;
            energies.contact += theirs.contact;
            energies.damping += theirs.damping;
            gravityWork += theirs.external;
            const double momentum = momentumHere - momentumThere + planeMass * planeVelocity;
            if (channels.velocity.empty())
                initialMomentum = momentum;
            worstMomentum = std::max(worstMomentum, std::abs(momentum - initialMomentum) / (body.totalMass * scenario.speed + rival->totalMass * scenario.opponentSpeed));
        }
        const double total = energies.kinetic + energies.elastic + energies.plastic + energies.barrier + energies.contact + energies.damping - gravityWork -
                             (rival ? 0.0 : energies.frame);
        channels.velocity.push_back(velocity);
        channels.acceleration.push_back(elapsed > 0 ? (velocity - previousVelocity) / elapsed / standardGravity : 0.0);
        channels.displacement.push_back(c.centre.x + planeTravel - startX);
        channels.barrierForce.push_back(force);
        channels.kineticEnergy.push_back(energies.kinetic);
        channels.internalEnergy.push_back(energies.internal());
        channels.dissipatedEnergy.push_back(energies.barrier + energies.contact + energies.damping);
        channels.totalEnergy.push_back(total);
        previousVelocity = velocity;
        previousSampleTime = solver->time();
        if (channels.velocity.size() == 1)
            initialEnergy = total;
        // Dissipation only grows. Where the energy dissipated in the structure or in contact falls back, the integration
        // created energy: the largest such fall, against the initial energy, measures how far the computation can be trusted.
        const double structural = energies.plastic + energies.damping;
        const double contact = energies.contact + energies.barrier;
        mostStructural = std::max(mostStructural, structural);
        mostContact = std::max(mostContact, contact);
        if (initialEnergy > 0)
            worstEnergy = std::max({worstEnergy, (mostStructural - structural) / initialEnergy, (mostContact - contact) / initialEnergy,
                                    std::abs(total - initialEnergy) / initialEnergy});
        if (!std::isfinite(energies.kinetic) || energies.kinetic > 20 * initialEnergy)
            diverged = true;
    }

    void record() {
        const Body::Cabin c = body.cabin();
        Frame frame;
        frame.time = solver->time();
        const std::size_t nodes = scene.vehicle.mesh.nodes.size();
        const Vec3 travel{planeTravel, 0, 0};
        const auto x = solver->positions();
        frame.positions.reserve(nodes);
        for (const Vec3& p : x)
            frame.positions.emplace_back(Vec3f(p + travel));
        frame.plasticStrain.resize(nodes);
        frame.stress.resize(nodes);
        solver->nodalFields(std::span(frame.plasticStrain).first(x.size()), std::span(frame.stress).first(x.size()));
        frame.barrierCrush.assign(solver->barrierCrush().begin(), solver->barrierCrush().end());
        frame.cabin = {c.centre + travel - c.rotation.rotate(body.cabinOrigin), c.rotation};
        if (rival) {
            const Opponent& opponent = *scene.opponent;
            for (const Vec3& p : rival->solver->positions())
                frame.positions.emplace_back(Vec3f(opponent.toWorld(p) + travel));
            rival->solver->nodalFields(std::span(frame.plasticStrain).subspan(x.size()), std::span(frame.stress).subspan(x.size()));
            // The pose of its passenger cell, turned into the world: there, the cell started turned half a turn.
            const Body::Cabin o = rival->cabin();
            const Quat half = Quat::fromAxisAngle({0, 0, 1}, pi);
            const Quat rotation = half * o.rotation * half.conjugate();
            const Vec3 start = opponent.toWorld(rival->cabinOrigin);
            frame.opponentCabin = {opponent.toWorld(o.centre) + travel - rotation.rotate(start), rotation};
        }
        updateGlazing(frame);
        frames.push_back(std::move(frame));
    }
};

Simulation::Simulation(const Scenario& scenario) : state(std::make_unique<State>()) {
    State& s = *state;
    s.scenario = scenario;
    s.scene = buildScene(scenario);
    const bool twoVehicles = s.scene.opponent.has_value();

    SolverOptions options;
    options.kind = scenario.solver;
    options.meshSize = s.scene.vehicle.spec.meshSize;
    options.obstacle = s.scene.obstacle;
    options.vehicle = &s.scene.vehicle.spec;
    options.sideImpact = scenario.kind == ScenarioKind::sidePole;
    options.columns = !options.sideImpact && (scenario.azimuth != 0 || scenario.elevation != 0);
    switch (scenario.kind) {
    case ScenarioKind::fullWidthFrontal: options.engagement = 1.0; break;
    case ScenarioKind::offsetDeformable: options.engagement = 0.35 + 0.65 * scenario.overlap; break;
    case ScenarioKind::smallOverlap: options.engagement = 0.60 + 0.60 * scenario.overlap; break;
    case ScenarioKind::frontalPole: options.engagement = 0.55; break;
    case ScenarioKind::obliqueWall: options.engagement = 0.80; break;
    case ScenarioKind::sidePole: options.engagement = 1.0; break;
    // Two vehicles engage each other over what their fronts share: less when one is offset, or rides over the other.
    case ScenarioKind::vehicleToVehicle: options.engagement = 0.35 + 0.65 * std::clamp(std::min(scenario.overlap, s.scene.facing / 0.9), 0.0, 1.0); break;
    }
    if (twoVehicles) {
        // The plane starts with the velocity that lets both vehicles reach it at the same instant.
        const Opponent& opponent = *s.scene.opponent;
        s.planeVelocity = 0.5 * (scenario.speed - opponent.speed);
        s.body.start(opponent.first, options, {scenario.speed - s.planeVelocity, 0, 0});
        SolverOptions theirs = options;
        theirs.obstacle = opponent.obstacle;
        theirs.vehicle = &opponent.vehicle.spec;
        theirs.engagement = 0.35 + 0.65 * std::clamp(std::min(scenario.overlap, opponent.facing / 0.9), 0.0, 1.0);
        // Both structures advance with the same step, the shorter of the two.
        Body probe;
        probe.start(opponent.vehicle.mesh, theirs, {});
        const double shared = std::min(s.solver->timeStep(), probe.solver->timeStep());
        options.timeStep = theirs.timeStep = shared;
        s.body = Body{};
        s.body.start(opponent.first, options, {scenario.speed - s.planeVelocity, 0, 0});
        s.rival.emplace().start(opponent.vehicle.mesh, theirs, {opponent.speed + s.planeVelocity, 0, 0});
        s.planeMass = 0.02 * (s.body.totalMass + s.rival->totalMass);
        s.previousRivalVelocity = -opponent.speed;
        s.rivalStartX = s.rival->cabinOrigin.x;
    } else {
        s.body.start(s.scene.vehicle.mesh, options, s.scene.velocity);
    }
    s.prepareGlazing();
    s.startX = s.body.cabinOrigin.x;
    s.previousVelocity = s.scene.velocity.x;
    s.sample();
    s.record();
    s.nextSample = s.channels.period;
    s.nextFrame = frameInterval;
}

Simulation::~Simulation() = default;
Simulation::Simulation(Simulation&&) noexcept = default;
Simulation& Simulation::operator=(Simulation&&) noexcept = default;

bool Simulation::advance(double wallBudget) {
    State& s = *state;
    const auto start = std::chrono::steady_clock::now();
    const auto spent = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
    while (!finished()) {
        for (int burst = 0; burst < 16 && !finished(); ++burst) {
            s.step();
            // A small tolerance keeps the samples on their grid despite rounding.
            if (s.solver->time() >= s.nextSample - 1e-12) {
                s.sample();
                s.nextSample += s.channels.period;
            }
            if (s.solver->time() >= s.nextFrame - 1e-12) {
                s.record();
                s.nextFrame += frameInterval;
            }
        }
        if (spent() >= wallBudget)
            break;
    }
    s.wallTime += spent();
    return !finished();
}

bool Simulation::finished() const {
    return state->diverged || state->solver->time() >= state->scenario.duration - 1e-12;
}
double Simulation::progress() const {
    return std::clamp(state->solver->time() / state->scenario.duration, 0.0, 1.0);
}
const Scenario& Simulation::scenario() const { return state->scenario; }
const Scene& Simulation::scene() const { return state->scene; }
const std::vector<Frame>& Simulation::frames() const { return state->frames; }
const Channels& Simulation::channels() const { return state->channels; }
std::span<const float> Simulation::triangleFailure() const { return state->glazing.gone; }
const Glazing& Simulation::glazing() const { return state->glazing; }
void Simulation::strike(std::size_t pane, double time, const Vec3& where, bool through) { state->strike(pane, time, where, through); }
bool Simulation::diverged() const { return state->diverged; }

std::vector<double> Simulation::filteredAcceleration() const {
    return filterChannel(state->channels.acceleration, state->channels.period, ChannelClass::cfc60);
}

Summary Simulation::summary() const {
    const State& s = *state;
    const Channels& c = s.channels;
    Summary result;
    result.initialEnergy = s.initialEnergy;
    result.energyError = s.worstEnergy;
    result.redistributedMass = s.solver->redistributedMass();
    result.timeStep = s.solver->timeStep();
    result.steps = s.steps;
    result.wallTime = s.wallTime;
    if (c.size() < 3)
        return result;
    const std::vector<double> acceleration = filteredAcceleration();
    const std::vector<double> force = filterChannel(c.barrierForce, c.period, ChannelClass::cfc60);
    result.peakDeceleration = -std::ranges::min(acceleration);
    result.peakBarrierForce = std::ranges::max(force);
    const double initial = c.velocity.front();
    // First contact: the obstacle starts to push back.
    std::size_t contact = 0;
    while (contact + 1 < c.size() && c.barrierForce[contact] < 1000.0)
        ++contact;
    // The vehicle is stopped once it has the velocity of what it hit: none for a barrier, that of the opponent otherwise.
    const bool twoVehicles = !c.opponentVelocity.empty();
    const auto closing = [&](std::size_t i) { return c.velocity[i] - (twoVehicles ? c.opponentVelocity[i] : 0.0); };
    std::size_t stop = contact;
    while (stop + 1 < c.size() && closing(stop) > 0)
        ++stop;
    result.timeOfZeroVelocity = closing(stop) <= 0 ? static_cast<double>(stop) * c.period : 0.0;
    if (twoVehicles) {
        // Crush is measured against the plane where the vehicles meet.
        double here = 0, there = 0;
        for (std::size_t i = contact; i < c.size(); ++i) {
            here = std::max(here, (c.displacement[i] - c.interfaceTravel[i]) - (c.displacement[contact] - c.interfaceTravel[contact]));
            // The opponent's passenger cell travels with its velocity; what it nears the plane by is its crush.
            there = std::max(there, s.opponentApproach[i] - s.opponentApproach[contact]);
        }
        result.dynamicCrush = here;
        result.opponentCrush = there;
        const std::vector<double> theirs = filterChannel(c.opponentAcceleration, c.period, ChannelClass::cfc60);
        result.opponentPeakDeceleration = std::ranges::max(theirs);
        result.opponentVelocityChange = std::ranges::max(c.opponentVelocity) - c.opponentVelocity.front();
        result.momentumError = s.worstMomentum;
    } else {
        result.dynamicCrush = std::ranges::max(c.displacement) - c.displacement[contact];
    }
    const double lowest = std::ranges::min(c.velocity);
    result.reboundVelocity = std::max(0.0, -lowest);
    result.velocityChange = initial - lowest;
    if (stop > contact)
        result.meanDeceleration = (initial - c.velocity[stop]) / (static_cast<double>(stop - contact) * c.period) / standardGravity;
    return result;
}

}  // namespace impactsim
