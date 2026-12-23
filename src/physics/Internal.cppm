// SPDX-License-Identifier: Apache-2.0
// What the solvers share and do not show: mesh topology, stable masses, contact, bars, explicit time integration.
module impactsim.physics:internal;

import std;
import impactsim.core;
import impactsim.model;
import :api;

namespace impactsim::physics {

inline constexpr float never = std::numeric_limits<float>::infinity();

/// An edge of the triangulation with the triangles that share it and their opposite nodes.
struct Edge {
    std::uint32_t a = 0, b = 0;
    std::array<std::uint32_t, 2> triangle{};
    std::array<std::uint32_t, 2> opposite{};
    std::uint32_t count = 0;  ///< number of triangles on the edge; only the first two are kept
};
std::vector<Edge> buildEdges(const Mesh& mesh);

/// Nodal masses such that node i weighs at least `required[i]`, taken from the non-structural mass the body carries.
/// `moved` is the fraction of the total mass that changed place; above 1, there was not enough mass to move.
struct MassPlan {
    std::vector<double> mass;
    double moved = 0;
};
MassPlan stableMasses(const Mesh& mesh, std::span<const double> required);

/// An elastoplastic bar between two nodes, with linear hardening and an optional brittle failure.
struct Bar {
    std::uint32_t a = 0, b = 0;
    double rest = 0;        ///< m
    double stiffness = 0;   ///< N/m
    double yield = 0;       ///< N
    double hardening = 0;   ///< N per metre of plastic elongation
    double damper = 0;      ///< N s/m
    double failure = 1e30;  ///< strain at which a brittle bar breaks
    double plastic = 0;     ///< plastic elongation, m
    double worked = 0;      ///< accumulated absolute plastic elongation, m
    double force = 0;       ///< last axial force, N (tension positive)
    double section = 1e-4;  ///< m², to report a stress
    std::array<std::uint32_t, 2> triangle{~0u, ~0u};  ///< triangles that fail with the bar
    bool broken = false;
};

struct BarEnergies {
    double elastic = 0;
    double plasticWork = 0;  ///< dissipated during this call
    double dampingWork = 0;  ///< dissipated during this call
};
/// Adds the forces of the bars to `f` and advances their plastic state over `dt`.
BarEnergies applyBars(std::span<Bar> bars, std::span<const Vec3> x, std::span<const Vec3> v, std::span<Vec3> f, double dt, double now,
                      std::span<float> triangleFailure);

/// Breaks the bars of the triangles that have all failed: those of a pane that was released.
void releaseBars(std::span<Bar> bars, std::span<const float> triangleFailure);

/// Penalty contact of the nodes with the obstacle, the ground and each other.
class Contact {
public:
    Contact(const Mesh& mesh, const SolverOptions& options, std::span<const double> mass, double dt);

    /// Adds contact forces to `f` for the state (x, v) and accounts for the energy they store or dissipate over `dt`.
    void apply(std::span<const Vec3> x, std::span<const Vec3> v, std::span<Vec3> f, double dt);

    [[nodiscard]] Vec3 reaction() const { return obstacleReaction; }
    [[nodiscard]] double stored() const { return storedEnergy; }
    [[nodiscard]] double dissipated() const { return dissipatedEnergy; }
    [[nodiscard]] double barrierEnergy() const { return crushEnergy; }
    [[nodiscard]] std::span<const float> barrierCrush() const { return crush; }

private:
    void findPairs(std::span<const Vec3> x);

    SolverOptions options;
    std::vector<Vec3> reference;
    std::vector<double> stiffness;  ///< penalty stiffness of each node, N/m
    std::vector<double> nodeMass;
    double radius = 0.03;
    double obstacleReach = 0;
    struct Pair {
        std::uint32_t a, b;
        double threshold;
        double stiffness;
    };
    std::vector<Pair> pairs;
    std::vector<const Pair*> active;
    std::vector<std::uint16_t> touching;  ///< contacts each node carries in this step
    int stepsSincePairs = 1 << 30;
    Vec3 obstacleReaction;
    double storedEnergy = 0, dissipatedEnergy = 0, crushEnergy = 0;
    std::vector<float> crush;
    std::vector<std::uint8_t> throughFace;  ///< nodes that reached the honeycomb through its face
    static constexpr double entryDepth = 0.01, sideDepth = 0.002;
    std::vector<double> cellDepth;
    std::vector<std::uint32_t> cellCount;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> cellNodes;
};

/// Explicit central-difference integration with gravity and contact; a solver adds its internal forces.
class ExplicitSolver : public StructuralSolver {
public:
    void step() final;
    [[nodiscard]] Energies energies() const final;

protected:
    ExplicitSolver(const Mesh& mesh, const SolverOptions& options);
    /// Sets the masses and the time step; call once the solver knows the stiffness its nodes see.
    void initialise(const Mesh& mesh, std::span<const double> nodalStiffness);
    /// Adds internal forces to `f` and returns the elastic energy; plastic and damping work are accumulated in `energy`.
    virtual double internalForces() = 0;

    SolverOptions options;
    std::vector<Vec3> f;
    std::vector<Vec3> x0;
    Energies energy;
    std::vector<Vec3> internalBefore, contactBefore;  ///< forces of the previous step
    double internalWork = 0, contactWork = 0;
    std::unique_ptr<Contact> contact;
};

std::unique_ptr<StructuralSolver> makeFiniteElementSolver(const Mesh& mesh, const SolverOptions& options);
std::unique_ptr<StructuralSolver> makeMassSpringSolver(const Mesh& mesh, const SolverOptions& options);
std::unique_ptr<StructuralSolver> makePositionBasedSolver(const Mesh& mesh, const SolverOptions& options);
std::unique_ptr<StructuralSolver> makeLumpedParameterSolver(const Mesh& mesh, const SolverOptions& options);

/// Stiffness of an edge of a membrane as an equivalent bar, after Van Gelder: Young's modulus times thickness times the area
/// of the adjacent triangles over the squared length.
struct EdgeSection {
    double stiffness = 0;  ///< N/m
    double section = 0;    ///< m²
    double yield = 0;      ///< N
    double hardening = 0;  ///< N/m
    double failure = 1e30;
    bool brittle = false;
};
EdgeSection edgeSection(const Mesh& mesh, const Edge& edge);

/// Stiffness of a link, capped at what a spot weld or a bush really offers.
inline constexpr double maximumLinkStiffness = 1.5e8;

}  // namespace impactsim::physics
