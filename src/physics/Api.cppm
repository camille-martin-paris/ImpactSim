// SPDX-License-Identifier: Apache-2.0
// The mechanics of a crash: four structural solvers behind one interface, the contact with obstacles or with another vehicle, and the simulation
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
    double frame = 0;        ///< work of the inertial force of an accelerated frame of computation
    [[nodiscard]] double internal() const { return elastic + plastic; }
    /// Everything accounted for: equals the initial kinetic energy when the energy balance is exact.
    [[nodiscard]] double total() const { return kinetic + elastic + plastic + barrier + contact + damping - external - frame; }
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
    /// For the lumped-parameter model: the vehicle is not square to its travel, and each of its columns along X is crushed
    /// from the moment the obstacle reaches it.
    bool columns = false;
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

    // A structure may be computed in a frame that accelerates, such as that of a barrier that moves: it then sees its
    // obstacle at rest, and every node the same inertial acceleration.
    /// The acceleration every node takes from the frame, opposite to that of the frame, until set again.
    void setFrameAcceleration(const Vec3& acceleration) { frameAcceleration = acceleration; }
    /// Mass that the obstacle held rigidly during the last step: its reaction changes at once with the acceleration of the
    /// frame, by this mass times it. Zero for a solver whose contact is a penalty.
    [[nodiscard]] double heldMass() const { return rigidlyHeld; }
    /// Impulse the obstacle gave during the last step beyond its reported force, N s: a mass stopped dead on it.
    [[nodiscard]] Vec3 obstacleImpulse() const { return impulse; }
    /// Momentum in the frame of computation, kg m/s.
    [[nodiscard]] virtual Vec3 momentum() const {
        Vec3 sum;
        for (std::size_t i = 0; i < v.size(); ++i)
            sum += v[i] * mass[i];
        return sum;
    }

    /// Takes triangles out of the structure, as if they had failed now: a pane of tempered glass that has shattered.
    virtual void release(std::span<const std::uint32_t> triangles) {
        for (const std::uint32_t triangle : triangles)
            if (triangle < failure.size())
                failure[triangle] = std::min(failure[triangle], static_cast<float>(now));
    }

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
    Vec3 frameAcceleration;
    double frameWork = 0;
    double rigidlyHeld = 0;
    Vec3 impulse;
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
    Pose opponentCabin;                ///< that of the opponent, in a vehicle-to-vehicle impact
};

// -------------------------------------------------------------------------------------------------------------- glazing

/// A piece of a pane of tempered glass that has shattered: it leaves with the velocity the pane had, and falls.
struct Shard {
    Vec3f position, velocity;  ///< when the pane broke
    float time = 0;            ///< s
    float size = 0.03f;        ///< m
    std::uint32_t seed = 0;    ///< tells the shards apart: how each one is turned
    std::uint32_t pane = 0;    ///< the pane it comes from

    /// Where the shard is at `instant`, s: a free fall down to the ground, where it stays.
    [[nodiscard]] Vec3f at(double instant) const;
};

/// The state of the glazing of the vehicles of a scene. Laminated glass cracks and stays; tempered glass leaves its frame
/// whole, as shards.
struct Glazing {
    std::vector<Pane> panes;      ///< of the vehicle, then of its opponent; their triangles are those of the mesh of the scene
    std::vector<float> broken;    ///< when each pane first broke, s, or infinity
    std::vector<float> cracked;   ///< for each triangle of the mesh: when it cracked, or infinity
    std::vector<float> gone;      ///< for each triangle of the mesh: when it left the structure, or infinity
    std::vector<Shard> shards;
};

/// Time histories sampled every `period` seconds.
struct Channels {
    double period = 1e-4;
    std::vector<double> velocity;        ///< of the passenger cell along X, m/s
    std::vector<double> acceleration;    ///< of the passenger cell along X, g, unfiltered
    std::vector<double> displacement;    ///< of the passenger cell along X since the start, m
    std::vector<double> barrierForce;    ///< N, along X; between the two vehicles in a vehicle-to-vehicle impact
    std::vector<double> opponentVelocity;      ///< of the passenger cell of the opponent along X, m/s; empty without one
    std::vector<double> opponentAcceleration;  ///< g, unfiltered, positive when it is slowed
    std::vector<double> interfaceTravel;       ///< of the plane where two vehicles meet, m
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
    double timeOfZeroVelocity = 0;  ///< s; with an opponent, when the two vehicles have the same velocity
    double opponentVelocityChange = 0;    ///< m/s
    double opponentPeakDeceleration = 0;  ///< g, CFC 60
    double opponentCrush = 0;             ///< m
    double momentumError = 0;             ///< largest relative drift of the momentum of two vehicles along X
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
    /// When each triangle left the structure, or infinity: a ruptured element, a piece of a pane that shattered.
    [[nodiscard]] std::span<const float> triangleFailure() const;
    [[nodiscard]] const Glazing& glazing() const;
    /// Something other than the structure hit a pane at `time`, at the point `where` of the world: the head of a dummy. A
    /// tempered pane shatters. A laminated one cracks around the point, and with `through` it is torn there and leaves a
    /// hole. The structure, already computed, keeps the stiffness of the pane.
    void strike(std::size_t pane, double time, const Vec3& where, bool through);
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
