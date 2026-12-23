// SPDX-License-Identifier: Apache-2.0
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim {

struct Simulation::State {
    Scenario scenario;
    Scene scene;
    std::unique_ptr<StructuralSolver> solver;
    std::vector<Frame> frames;
    Channels channels;
    std::vector<std::uint32_t> cabinNodes;
    Vec3 cabinOrigin;       ///< centroid of the passenger cell before the impact
    Quat cabinRotation;
    double nextFrame = 0;
    double nextSample = 0;
    double previousVelocity = 0;
    double previousSampleTime = 0;
    double startX = 0;
    double initialEnergy = 0;
    double worstEnergy = 0;
    double mostStructural = 0, mostContact = 0;
    double wallTime = 0;
    std::size_t steps = 0;
    bool diverged = false;

    /// Centroid, mean velocity and rotation of the passenger cell.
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
            covariance = covariance + outer(x[node] - result.centre, scene.vehicle.mesh.nodes[node] - cabinOrigin) * mass[node];
        cabinRotation = extractRotation(covariance, cabinRotation, 4);
        result.rotation = cabinRotation;
        return result;
    }

    void sample() {
        const Cabin c = cabin();
        const Energies energies = solver->energies();
        const double elapsed = solver->time() - previousSampleTime;
        channels.velocity.push_back(c.velocity.x);
        channels.acceleration.push_back(elapsed > 0 ? (c.velocity.x - previousVelocity) / elapsed / standardGravity : 0.0);
        channels.displacement.push_back(c.centre.x - startX);
        channels.barrierForce.push_back(-solver->obstacleForce().x);
        channels.kineticEnergy.push_back(energies.kinetic);
        channels.internalEnergy.push_back(energies.internal());
        channels.dissipatedEnergy.push_back(energies.barrier + energies.contact + energies.damping);
        channels.totalEnergy.push_back(energies.total());
        previousVelocity = c.velocity.x;
        previousSampleTime = solver->time();
        // Dissipation only grows. Where the energy dissipated in the structure or in contact falls back, the integration
        // created energy: the largest such fall, against the initial energy, measures how far the computation can be trusted.
        const double structural = energies.plastic + energies.damping;
        const double contact = energies.contact + energies.barrier;
        mostStructural = std::max(mostStructural, structural);
        mostContact = std::max(mostContact, contact);
        if (initialEnergy > 0)
            worstEnergy = std::max({worstEnergy, (mostStructural - structural) / initialEnergy, (mostContact - contact) / initialEnergy,
                                    std::abs(energies.total() - initialEnergy) / initialEnergy});
        if (!std::isfinite(energies.kinetic) || energies.kinetic > 20 * initialEnergy)
            diverged = true;
    }

    void record() {
        const Cabin c = cabin();
        Frame frame;
        frame.time = solver->time();
        const auto x = solver->positions();
        frame.positions.reserve(x.size());
        for (const Vec3& p : x)
            frame.positions.emplace_back(Vec3f(p));
        frame.plasticStrain.resize(x.size());
        frame.stress.resize(x.size());
        solver->nodalFields(frame.plasticStrain, frame.stress);
        frame.barrierCrush.assign(solver->barrierCrush().begin(), solver->barrierCrush().end());
        frame.cabin = {c.centre - c.rotation.rotate(cabinOrigin), c.rotation};
        frames.push_back(std::move(frame));
    }
};

Simulation::Simulation(const Scenario& scenario) : state(std::make_unique<State>()) {
    State& s = *state;
    s.scenario = scenario;
    s.scene = buildScene(scenario);
    const Mesh& mesh = s.scene.vehicle.mesh;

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
    }
    s.solver = makeSolver(mesh, options);
    s.solver->setVelocity(s.scene.velocity);

    double total = 0;
    const auto mass = s.solver->masses();
    for (std::uint32_t node = 0; node < mesh.nodes.size(); ++node)
        if (mesh.flags[node] & nodeCabin) {
            s.cabinNodes.push_back(node);
            s.cabinOrigin += mesh.nodes[node] * mass[node];
            total += mass[node];
        }
    s.cabinOrigin /= total;
    s.startX = s.cabinOrigin.x;
    s.previousVelocity = s.scene.velocity.x;
    s.initialEnergy = s.solver->energies().kinetic;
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
            s.solver->step();
            ++s.steps;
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
std::span<const float> Simulation::triangleFailure() const { return state->solver->triangleFailure(); }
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
    std::size_t stop = contact;
    while (stop + 1 < c.size() && c.velocity[stop] > 0)
        ++stop;
    result.timeOfZeroVelocity = c.velocity[stop] <= 0 ? static_cast<double>(stop) * c.period : 0.0;
    result.dynamicCrush = std::ranges::max(c.displacement) - c.displacement[contact];
    const double lowest = std::ranges::min(c.velocity);
    result.reboundVelocity = std::max(0.0, -lowest);
    result.velocityChange = initial - lowest;
    if (stop > contact)
        result.meanDeceleration = (initial - c.velocity[stop]) / (static_cast<double>(stop - contact) * c.period) / standardGravity;
    return result;
}

}  // namespace impactsim
