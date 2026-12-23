// SPDX-License-Identifier: Apache-2.0
// What a crash is made of before any solver runs: materials, the mesh of a vehicle generated from a few dimensions,
// the obstacles it meets, and the scenario that puts them together.
//
// World axes: X is the direction of travel, Y is to the left, Z is up, the ground is the plane z = 0. A vehicle is built
// with its foremost point at x = 0 and its length along negative X, then placed by the scenario.
export module impactsim.model;

import std;
import impactsim.core;

export namespace impactsim {

// ------------------------------------------------------------------------------------------------------------ materials

struct Material {
    std::string name;
    double density = 7850;           ///< kg/m³
    double young = 210e9;            ///< Pa
    double poisson = 0.3;
    double yieldStress = 250e6;      ///< Pa
    double hardeningModulus = 1.0e9; ///< Pa, linear isotropic hardening
    double failureStrain = 1e9;      ///< effective plastic strain (or, for a brittle material, strain) at which an element is removed
    bool brittle = false;            ///< fails on total strain, without plastic flow: glass
};

/// The materials of a body in white and of what surrounds it, with typical handbook values.
namespace materials {
Material mildSteel();        ///< deep-drawing steel of outer panels
Material highStrengthSteel(); ///< dual-phase steel of rails and reinforcements
Material boronSteel();       ///< press-hardened steel of pillars and bumper beams
Material aluminium();        ///< cast aluminium of the powertrain
Material laminatedGlass();   ///< two sheets on a plastic interlayer: it cracks and holds together
Material temperedGlass();    ///< toughened glass: stronger, and it falls to pieces when it breaks
Material polymer();          ///< polypropylene of bumper fascias
Material rubber();           ///< a tyre, as an equivalent membrane
}  // namespace materials

// ----------------------------------------------------------------------------------------------------------------- mesh

enum class PartKind : std::uint8_t { panel, structure, glass, fascia, powertrain, tyre, rim, light, underbody };

/// How the renderer textures a part in its realistic mode.
enum class Surface : std::uint8_t { paint, metal, glass, plastic, rubber, light };

struct Part {
    std::string name;
    PartKind kind = PartKind::panel;
    Surface surface = Surface::paint;
    std::uint32_t material = 0;
    double thickness = 0.001;  ///< m
    std::array<float, 3> colour{0.7f, 0.7f, 0.7f};
};

struct Triangle {
    std::array<std::uint32_t, 3> nodes{};
    std::uint32_t part = 0;
};

/// A bar between two nodes: a spot weld, a suspension arm, an engine mount.
struct Link {
    std::uint32_t a = 0, b = 0;
    double area = 1e-4;  ///< cross-section, m²
    std::uint32_t material = 0;
};

enum NodeFlag : std::uint8_t {
    nodeCabin = 1,   ///< belongs to the passenger cell, whose motion the occupants follow
    nodeWheel = 2,   ///< belongs to a wheel
    nodeInternal = 4 ///< inside the body: not drawn in views that show the skin only
};

/// A deformable structure: nodes carrying mass, triangular shells and bars.
struct Mesh {
    std::vector<Vec3> nodes;              ///< reference positions, m
    std::vector<double> addedMass;        ///< non-structural mass carried by each node, kg
    std::vector<std::uint8_t> flags;      ///< NodeFlag bits
    std::vector<Triangle> triangles;
    std::vector<Link> links;
    std::vector<Part> parts;
    std::vector<Material> materials;

    std::uint32_t addNode(const Vec3& position, std::uint8_t nodeFlags = 0);
    /// Mass of each node: a third of each adjacent shell, half of each bar, and its added mass.
    [[nodiscard]] std::vector<double> lumpedMasses() const;
    [[nodiscard]] double totalMass() const;
    [[nodiscard]] std::pair<Vec3, Vec3> bounds() const;
    /// Rotates about the vertical axis through the origin, then translates.
    void place(double yaw, const Vec3& translation);
    void place(const Quat& rotation, const Vec3& translation);
};

/// The mesh as a Wavefront OBJ text, one group per part, with `positions` in place of the reference positions when given.
std::string toWavefrontObj(const Mesh& mesh, std::span<const Vec3> positions = {});

// -------------------------------------------------------------------------------------------------------------- vehicle

enum class VehicleKind : int { cityCar = 0, sedan = 1, suv = 2, van = 3 };

/// The dimensions a vehicle is generated from, in metres and kilograms.
struct VehicleSpec {
    std::string name;
    VehicleKind kind = VehicleKind::sedan;
    double length = 4.6, width = 1.8, height = 1.45;
    double wheelbase = 2.7, frontOverhang = 0.9, track = 1.55;
    double groundClearance = 0.16;
    double hoodHeight = 0.95;    ///< at the base of the windscreen
    double noseHeight = 0.72;    ///< top of the front end
    double hoodLength = 1.15;    ///< from the nose to the base of the windscreen
    double windscreenRun = 0.75; ///< horizontal run of the windscreen
    double roofEnd = 3.35;       ///< distance from the nose where the roof starts to fall
    double rearGlassRun = 0.7;   ///< horizontal run of the rear window or tailgate
    double deckHeight = 1.0;     ///< height of the boot lid, or of the tail for a one-box or two-box body
    double tumblehome = 0.22;    ///< inward lean of the side glass, m per m
    double wheelRadius = 0.32, wheelWidth = 0.21;
    double mass = 1450;          ///< kerb mass
    double powertrainMass = 190;
    std::array<float, 3> colour{0.62f, 0.07f, 0.08f};
    double meshSize = 0.10;      ///< target edge length of the body shell
};

VehicleSpec vehicleSpec(VehicleKind kind);

/// A seating position, in the frame the vehicle was built in.
struct Seat {
    Vec3 hPoint;            ///< hip point of the occupant
    double backAngle = 0.4; ///< recline of the seat back from vertical, rad
    Vec3 steeringWheel;     ///< centre of the wheel rim; unused for a passenger
    bool hasSteeringWheel = false;
    Vec3 dRing;             ///< upper belt anchor on the B pillar
    Vec3 buckle;            ///< inboard anchor
    Vec3 lapAnchor;         ///< outboard lower anchor
    double kneeBolsterX = 0; ///< plane the knees meet
    double toePanX = 0;      ///< plane the feet rest against
    double floorZ = 0;
    double side = 1;         ///< +1 on the left of the vehicle, -1 on the right
    int row = 0;             ///< 0 in front, 1 behind: there the knee bolster and the toe pan are the back of the seat in front
};

enum class PaneKind : std::uint8_t { windscreen, rearWindow, frontLeft, frontRight, rearLeft, rearRight };
inline constexpr int paneKindCount = 6;

/// A pane of the glazing. The windscreen is laminated: once cracked it stays in its frame. The other panes are tempered:
/// the first crack runs through the whole pane, which falls to pieces.
struct Pane {
    PaneKind kind = PaneKind::windscreen;
    bool laminated = false;
    std::vector<std::uint32_t> triangles;  ///< of the mesh of the vehicle
    // The opening the pane closes, in the frame the vehicle was built in: a rectangle around `centre`, in the plane of
    // normal `outward`, with `across` horizontal and `up` along the glass.
    Vec3 centre, outward, across, up;
    double halfAcross = 0, halfUp = 0;
};

struct Vehicle {
    VehicleSpec spec;
    Mesh mesh;
    std::vector<Seat> seats;             ///< driver (left-hand drive), front passenger, rear left, rear right
    std::vector<Pane> panes;
    std::array<Vec3, 4> wheelCentres{};  ///< front left, front right, rear left, rear right
    double cowlX = 0;                    ///< base of the windscreen
};

Vehicle buildVehicle(const VehicleSpec& spec);

// ------------------------------------------------------------------------------------------------------------ obstacles

enum class ObstacleKind : int {
    rigidWall = 0,          ///< full-width rigid barrier
    deformableBarrier = 1,  ///< offset deformable barrier: crushable aluminium honeycomb on a rigid block
    rigidBarrier = 2,       ///< narrow rigid barrier with a rounded edge, for small overlaps
    pole = 3,               ///< rigid vertical pole
    surface = 4             ///< the rigid surface where two vehicles meet, halfway between their two fronts
};

/// A fixed obstacle. A box is centred at `centre` with its faces turned by `yaw` about Z; a pole is a vertical cylinder.
struct Obstacle {
    ObstacleKind kind = ObstacleKind::rigidWall;
    Vec3 centre;
    Vec3 halfExtent{0.5, 2.0, 1.0};
    double yaw = 0;
    double radius = 0.127;          ///< of a pole, or of the rounded edges of a box
    double crushStrength = 0.342e6; ///< plateau pressure of a deformable face, Pa
    double crushDepth = 0.45;       ///< thickness of the deformable layer in front of the rigid block
    std::uint32_t gridY = 16, gridZ = 10;  ///< cells of the deformable face; points of a surface
    /// For a surface: x of the surface at the points of a grid over y and z, row after row from the lowest, and not a
    /// number where there is none; the solid is beyond it, towards +X. `centre` and `halfExtent` bound it.
    std::vector<float> surface;
    std::vector<float> inset;  ///< for a surface: at each point, how far the edge of the surface is, m
    double standoff = 0;       ///< for a surface: the gap left along X, on either side, where the two vehicles are nearest

    /// Signed distance from `p` to the rigid surface (negative inside) and the outward normal there.
    [[nodiscard]] std::pair<double, Vec3> distance(const Vec3& p) const;
    /// For a deformable barrier: the cell of the face in front of `p`, if `p` is in front of that face.
    [[nodiscard]] std::optional<std::uint32_t> faceCell(const Vec3& p) const;
    /// For a point within the outline of the face: the distance to the nearest side of the barrier, and that side's outward
    /// normal. A point deeper in the honeycomb than this came in through the side.
    [[nodiscard]] std::pair<double, Vec3> sideInset(const Vec3& p) const;
    /// Unit normal of the face the vehicle meets, pointing at the vehicle.
    [[nodiscard]] Vec3 faceNormal() const;
    /// Signed distance to the obstacle with its deformable layer intact.
    [[nodiscard]] double envelopeDistance(const Vec3& p) const;
    /// Depth of `p` behind the intact deformable face, along the face normal; negative in front of it.
    [[nodiscard]] double depthBehindFace(const Vec3& p) const;
    /// Centre of a cell of the deformable face, on the intact face.
    [[nodiscard]] Vec3 cellCentre(std::uint32_t cell) const;
    [[nodiscard]] double cellArea() const { return 4 * halfExtent.y * halfExtent.z / static_cast<double>(gridY * gridZ); }
};

// ------------------------------------------------------------------------------------------------------------- scenario

enum class SolverKind : int {
    lumpedParameter = 0,  ///< one-dimensional masses and crush springs
    massSpring = 1,       ///< three-dimensional network of masses and elastoplastic links
    finiteElement = 2,    ///< explicit finite elements: membrane shells with bending hinges
    positionBased = 3     ///< extended position-based dynamics
};

enum class ScenarioKind : int {
    fullWidthFrontal = 0,  ///< full-width rigid barrier, 50 km/h
    offsetDeformable = 1,  ///< 40 % overlap on a deformable barrier, 64 km/h
    smallOverlap = 2,      ///< 25 % overlap on a rigid barrier, 64 km/h
    frontalPole = 3,       ///< centred rigid pole, 50 km/h
    sidePole = 4,          ///< oblique side impact on a rigid pole, 32 km/h
    obliqueWall = 5,       ///< rigid barrier at 30 degrees, 48 km/h
    vehicleToVehicle = 6   ///< head-on impact with another vehicle, 50 km/h each
};
inline constexpr int scenarioKindCount = 7;

/// The dummies: the Hybrid III 50th percentile male, and the Hybrid III children of six and of three years. The child of
/// six sits on a booster cushion under the belt of the vehicle; the child of three in a forward-facing seat with a harness.
enum class DummyKind : int { adult = 0, child6 = 1, child3 = 2 };
inline constexpr int dummyKindCount = 3;

struct OccupantSetup {
    bool present = true;
    bool belted = true;      ///< the belt, or the harness of a child seat
    bool airbag = true;      ///< the frontal airbag; there is none behind
    bool sideAirbag = true;  ///< the side airbag
    DummyKind dummy = DummyKind::adult;
};

struct Scenario {
    ScenarioKind kind = ScenarioKind::fullWidthFrontal;
    VehicleKind vehicle = VehicleKind::sedan;
    SolverKind solver = SolverKind::finiteElement;
    double speed = kilometresPerHour(50);  ///< m/s along +X
    double overlap = 1.0;                  ///< fraction of the vehicle width that meets the obstacle
    double duration = 0.16;                ///< simulated time, s
    double meshSize = 0.10;                ///< m
    VehicleKind opponent = VehicleKind::sedan;     ///< the other vehicle of a vehicle-to-vehicle impact
    double opponentSpeed = kilometresPerHour(50);  ///< m/s, towards the first vehicle
    /// The attitude of each vehicle when it meets the obstacle, rad. Its azimuth turns it about the vertical away from the
    /// direction it travels in, nose to the left when positive. Its elevation lifts its nose (positive) about the rear
    /// wheels, or drops it (negative) about the front ones, as under braking. The velocity stays horizontal.
    double azimuth = 0, elevation = 0;
    double opponentAzimuth = 0, opponentElevation = 0;
    OccupantSetup driver{};
    OccupantSetup passenger{.present = false};
    OccupantSetup rearLeft{.present = false}, rearRight{.present = false};
};

/// Who sits where, in the order of the seats of a vehicle. The driver is an adult.
struct Seating {
    std::string_view seat;
    OccupantSetup setup;
};
[[nodiscard]] std::array<Seating, 4> seating(const Scenario& scenario);

/// The standard conditions of a test configuration: speed, overlap and duration.
Scenario scenarioPreset(ScenarioKind kind);

/// The other vehicle of a vehicle-to-vehicle impact. The two vehicles travel towards each other along X and meet on a rigid
/// surface that lies halfway between their two fronts, which each of them sees as an obstacle: a plane when the fronts
/// mirror each other, a ramp over the lower one when a nose is raised. The opponent is computed in a frame of its own,
/// turned half a turn about the vertical, in which it too travels along +X.
struct Opponent {
    Vehicle vehicle;    ///< in its own frame
    Obstacle obstacle;  ///< the surface where the vehicles meet, in that frame
    double facing = 1;  ///< share of its frontal outline that faces the first vehicle
    Mesh first;         ///< the mesh of the first vehicle alone
    double speed = 0;   ///< m/s, towards the first vehicle
    double lateral = 0; ///< y of its centreline in the world
    std::uint32_t firstNode = 0, firstTriangle = 0;  ///< where its nodes and triangles start in the mesh of the scene

    /// A point or a direction of the opponent's frame, in the world.
    [[nodiscard]] Vec3 toWorld(const Vec3& p) const { return {-p.x, lateral - p.y, p.z}; }
    [[nodiscard]] Vec3 turned(const Vec3& d) const { return {-d.x, -d.y, d.z}; }
};

/// The vehicle placed in the world and the obstacle it is about to meet, with a small gap between them. With an opponent,
/// the mesh of the vehicle also holds the nodes and the triangles of the opponent, after its own, so that what draws or
/// records the scene has both; the obstacle is then the plane where they meet, and is not shown.
struct Scene {
    Vehicle vehicle;
    Obstacle obstacle;
    double vehicleYaw = 0;
    Quat attitude{1, 0, 0, 0};  ///< of the vehicle in the world before the impact: its yaw, then its elevation
    double facing = 1;   ///< with an opponent, share of the frontal outline of the vehicle that faces it
    Vec3 vehicleOrigin;  ///< where the build frame of the vehicle is in the world
    Vec3 velocity;       ///< initial velocity of the vehicle
    std::optional<Opponent> opponent;

    /// A point of the vehicle's build frame, in the world before the impact.
    [[nodiscard]] Vec3 toWorld(const Vec3& local) const { return attitude.rotate(local) + vehicleOrigin; }
};

Scene buildScene(const Scenario& scenario);

std::string_view name(VehicleKind kind);
std::string_view name(ScenarioKind kind);
std::string_view name(SolverKind kind);
std::string_view name(ObstacleKind kind);
std::string_view name(PaneKind kind);
std::string_view name(DummyKind kind);

}  // namespace impactsim
