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

struct Simulation::State {
    Scenario scenario;
    Scene scene;
    Body body;
    std::optional<Body> rival;  ///< the opponent, in its own frame
    std::unique_ptr<StructuralSolver>& solver = body.solver;
    std::vector<Frame> frames;
    Channels channels;
    std::vector<float> failure;  ///< of the triangles of both vehicles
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
            const auto here = solver->triangleFailure(), there = rival->solver->triangleFailure();
            std::ranges::copy(here, failure.begin());
            std::ranges::copy(there, failure.begin() + static_cast<std::ptrdiff_t>(here.size()));
        }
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
    switch (scenario.kind) {
    case ScenarioKind::fullWidthFrontal: options.engagement = 1.0; break;
    case ScenarioKind::offsetDeformable: options.engagement = 0.35 + 0.65 * scenario.overlap; break;
    case ScenarioKind::smallOverlap: options.engagement = 0.60 + 0.60 * scenario.overlap; break;
    case ScenarioKind::frontalPole: options.engagement = 0.55; break;
    case ScenarioKind::obliqueWall: options.engagement = 0.80; break;
    case ScenarioKind::sidePole: options.engagement = 1.0; break;
    case ScenarioKind::vehicleToVehicle: options.engagement = 0.35 + 0.65 * std::clamp(scenario.overlap, 0.0, 1.0); break;
    }
    if (twoVehicles) {
        // The plane starts with the velocity that lets both vehicles reach it at the same instant.
        const Opponent& opponent = *s.scene.opponent;
        s.planeVelocity = 0.5 * (scenario.speed - opponent.speed);
        s.body.start(opponent.first, options, {scenario.speed - s.planeVelocity, 0, 0});
        SolverOptions theirs = options;
        theirs.obstacle = opponent.obstacle;
        theirs.vehicle = &opponent.vehicle.spec;
        // Both structures advance with the same step, the shorter of the two.
        Body probe;
        probe.start(opponent.vehicle.mesh, theirs, {});
        const double shared = std::min(s.solver->timeStep(), probe.solver->timeStep());
        options.timeStep = theirs.timeStep = shared;
        s.body = Body{};
        s.body.start(opponent.first, options, {scenario.speed - s.planeVelocity, 0, 0});
        s.rival.emplace().start(opponent.vehicle.mesh, theirs, {opponent.speed + s.planeVelocity, 0, 0});
        s.planeMass = 0.02 * (s.body.totalMass + s.rival->totalMass);
        s.failure.assign(s.scene.vehicle.mesh.triangles.size(), std::numeric_limits<float>::infinity());
        s.previousRivalVelocity = -opponent.speed;
        s.rivalStartX = s.rival->cabinOrigin.x;
    } else {
        s.body.start(s.scene.vehicle.mesh, options, s.scene.velocity);
    }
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
std::span<const float> Simulation::triangleFailure() const {
    return state->rival ? std::span<const float>(state->failure) : state->solver->triangleFailure();
}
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
