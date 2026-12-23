// SPDX-License-Identifier: Apache-2.0
// The mechanics of a crash: four structural solvers behind one interface, the contact with obstacles, and the simulation
// that runs a scenario and records what a post-processor shows.
export module impactsim.physics:api;

import std;
import impactsim.core;
import impactsim.model;

export namespace impactsim {

// --------------------------------------------------------------------------------------------------------------- solver

/// Where the energy of the structure is at an instant, in joules.
struct Energies {
    double kinetic = 0;
    double elastic = 0;      ///< recoverable strain energy
    double plastic = 0;      ///< dissipated by plastic flow in the structure
    double barrier = 0;      ///< absorbed by a deformable barrier
    double contact = 0;      ///< dissipated by friction and contact damping
    double damping = 0;      ///< dissipated by the numerical damping of the structure
    double external = 0;     ///< work of gravity
    [[nodiscard]] double internal() const { return elastic + plastic; }
    /// Everything accounted for: equals the initial kinetic energy when the energy balance is exact.
    [[nodiscard]] double total() const { return kinetic + elastic + plastic + barrier + contact + damping - external; }
};

struct SolverOptions {
    SolverKind kind = SolverKind::finiteElement;
    double timeStep = 0;          ///< s; 0 lets the solver choose
    double meshSize = 0.10;       ///< m, the target edge length of the mesh
    bool gravity = true;
    bool ground = true;
    bool selfContact = true;
    double damping = 0.03;        ///< fraction of critical damping of the structure's highest modes
    double friction = 0.25;       ///< coefficient of friction on the obstacle
    std::optional<Obstacle> obstacle;
    /// For the lumped-parameter model: the direction of travel is +X, and this fraction of the front structure is engaged.
    double engagement = 1.0;
    bool sideImpact = false;
    const VehicleSpec* vehicle = nullptr;
};

/// A deformable structure advancing in time. Positions and velocities are those of the nodes of the mesh it was made from.
class StructuralSolver {
public:
    virtual ~StructuralSolver() = default;

    /// Advances by one step of `timeStep()`.
    virtual void step() = 0;
    [[nodiscard]] virtual Energies energies() const = 0;
    /// Effective plastic strain and von Mises stress (Pa) at each node.
    virtual void nodalFields(std::span<float> plasticStrain, std::span<float> stress) const = 0;

    [[nodiscard]] double time() const { return now; }
    [[nodiscard]] double timeStep() const { return dt; }
    [[nodiscard]] std::span<const Vec3> positions() const { return x; }
    [[nodiscard]] std::span<const Vec3> velocities() const { return v; }
    [[nodiscard]] std::span<const double> masses() const { return mass; }
    /// Force the obstacle exerts on the structure, N.
    [[nodiscard]] Vec3 obstacleForce() const { return obstacleReaction; }
    /// Time at which each triangle failed, or infinity.
    [[nodiscard]] std::span<const float> triangleFailure() const { return failure; }
    /// Crush of each cell of a deformable barrier, m.
    [[nodiscard]] std::span<const float> barrierCrush() const { return crush; }
    /// Mass moved between nodes so that the time step is stable, as a fraction of the total mass.
    [[nodiscard]] double redistributedMass() const { return massMoved; }

    void setVelocity(const Vec3& velocity) { std::ranges::fill(v, velocity); }
    void setVelocity(std::size_t node, const Vec3& velocity) { v[node] = velocity; }
    void setPosition(std::size_t node, const Vec3& position) { x[node] = position; }

protected:
    double now = 0;
    double dt = 1e-5;
    std::vector<Vec3> x, v;
    std::vector<double> mass;
    Vec3 obstacleReaction;
    std::vector<float> failure;
    std::vector<float> crush;
    double massMoved = 0;
};

std::unique_ptr<StructuralSolver> makeSolver(const Mesh& mesh, const SolverOptions& options);

// ----------------------------------------------------------------------------------------------------------- simulation

/// Position and orientation of a rigid body.
struct Pose {
    Vec3 position;
    Quat rotation;
};

/// The state recorded at an instant, as a post-processor displays it.
struct Frame {
    double time = 0;
    std::vector<Vec3f> positions;
    std::vector<float> plasticStrain;  ///< per node
    std::vector<float> stress;         ///< per node, Pa
    std::vector<float> barrierCrush;   ///< per cell of a deformable barrier, m
    Pose cabin;                        ///< the passenger cell, relative to its pose before the impact
};

/// Time histories sampled every `period` seconds.
struct Channels {
    double period = 1e-4;
    std::vector<double> velocity;        ///< of the passenger cell along X, m/s
    std::vector<double> acceleration;    ///< of the passenger cell along X, g, unfiltered
    std::vector<double> displacement;    ///< of the passenger cell along X since the start, m
    std::vector<double> barrierForce;    ///< N, along X
    std::vector<double> kineticEnergy, internalEnergy, dissipatedEnergy, totalEnergy;  ///< J

    [[nodiscard]] std::size_t size() const { return velocity.size(); }
};

struct Summary {
    double initialEnergy = 0;       ///< J
    double peakDeceleration = 0;    ///< g, CFC 60
    double meanDeceleration = 0;    ///< g, between first contact and zero velocity
    double dynamicCrush = 0;        ///< m, largest travel of the passenger cell after first contact
    double velocityChange = 0;      ///< m/s, including the rebound
    double reboundVelocity = 0;     ///< m/s
    double timeOfZeroVelocity = 0;  ///< s
    double peakBarrierForce = 0;    ///< N, CFC 60
    double energyError = 0;         ///< largest relative drift of the energy balance
    double redistributedMass = 0;   ///< fraction of the mass
    double timeStep = 0;
    std::size_t steps = 0;
    double wallTime = 0;            ///< s spent computing
};

/// Runs a scenario. `advance` computes in slices, so that an interface stays responsive and can show the frames as they come.
class Simulation {
public:
    explicit Simulation(const Scenario& scenario);
    ~Simulation();
    Simulation(Simulation&&) noexcept;
    Simulation& operator=(Simulation&&) noexcept;

    /// Computes for about `wallBudget` seconds; false once the scenario's duration is reached.
    bool advance(double wallBudget = 0.05);
    [[nodiscard]] bool finished() const;
    /// True when the computation became unstable and was stopped.
    [[nodiscard]] bool diverged() const;
    [[nodiscard]] double progress() const;

    [[nodiscard]] const Scenario& scenario() const;
    [[nodiscard]] const Scene& scene() const;
    [[nodiscard]] const std::vector<Frame>& frames() const;
    [[nodiscard]] const Channels& channels() const;
    [[nodiscard]] std::span<const float> triangleFailure() const;
    /// Figures of merit of the run so far.
    [[nodiscard]] Summary summary() const;
    /// The acceleration of the passenger cell filtered to CFC 60, g.
    [[nodiscard]] std::vector<double> filteredAcceleration() const;

    static constexpr double frameInterval = 0.001;

private:
    struct State;
    std::unique_ptr<State> state;
};

}  // namespace impactsim
