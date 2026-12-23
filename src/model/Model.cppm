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
Material glass();            ///< laminated safety glass
Material polymer();          ///< polypropylene of bumper fascias
Material rubber();           ///< a tyre, as an equivalent membrane
Material stainlessSteel();   ///< austenitic 304 sheet, annealed
Material glassFibre();       ///< glass-reinforced polyester of a moulded underbody
}  // namespace materials

// ----------------------------------------------------------------------------------------------------------------- mesh

enum class PartKind : std::uint8_t { panel, structure, glass, fascia, powertrain, tyre, rim, light, underbody };

/// How the renderer textures a part in its realistic mode.
enum class Surface : std::uint8_t { paint, metal, glass, plastic, rubber, light, stainless };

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
};

/// The mesh as a Wavefront OBJ text, one group per part, with `positions` in place of the reference positions when given.
std::string toWavefrontObj(const Mesh& mesh, std::span<const Vec3> positions = {});

// -------------------------------------------------------------------------------------------------------------- vehicle

enum class VehicleKind : int { cityCar = 0, sedan = 1, suv = 2, van = 3, delorean = 4 };
inline constexpr int vehicleKindCount = 5;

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
    double rearWheelRadius = 0, rearWheelWidth = 0;  ///< 0: as at the front
    bool rearEngine = false;     ///< the powertrain sits over and behind the rear axle
    double seatHeight = 0;       ///< hip point above the floor; 0: from the height of the vehicle
    double seatBackAngle = 22;   ///< recline of the seat backs from vertical, degrees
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
};

struct Vehicle {
    VehicleSpec spec;
    Mesh mesh;
    std::vector<Seat> seats;             ///< driver first (left-hand drive), then front passenger
    std::array<Vec3, 4> wheelCentres{};  ///< front left, front right, rear left, rear right
    double cowlX = 0;                    ///< base of the windscreen
};

Vehicle buildVehicle(const VehicleSpec& spec);

// ------------------------------------------------------------------------------------------------------------ obstacles

enum class ObstacleKind : int {
    rigidWall = 0,          ///< full-width rigid barrier
    deformableBarrier = 1,  ///< offset deformable barrier: crushable aluminium honeycomb on a rigid block
    rigidBarrier = 2,       ///< narrow rigid barrier with a rounded edge, for small overlaps
    pole = 3                ///< rigid vertical pole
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
    std::uint32_t gridY = 16, gridZ = 10;  ///< cells of the deformable face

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
    obliqueWall = 5        ///< rigid barrier at 30 degrees, 48 km/h
};

struct OccupantSetup {
    bool present = true;
    bool belted = true;
    bool airbag = true;
};

struct Scenario {
    ScenarioKind kind = ScenarioKind::fullWidthFrontal;
    VehicleKind vehicle = VehicleKind::sedan;
    SolverKind solver = SolverKind::finiteElement;
    double speed = kilometresPerHour(50);  ///< m/s along +X
    double overlap = 1.0;                  ///< fraction of the vehicle width that meets the obstacle
    double duration = 0.16;                ///< simulated time, s
    double meshSize = 0.10;                ///< m
    OccupantSetup driver{};
    OccupantSetup passenger{.present = false};
};

/// The standard conditions of a test configuration: speed, overlap and duration.
Scenario scenarioPreset(ScenarioKind kind);

/// The vehicle placed in the world and the obstacle it is about to meet, with a small gap between them.
struct Scene {
    Vehicle vehicle;
    Obstacle obstacle;
    double vehicleYaw = 0;
    Vec3 vehicleOrigin;  ///< where the build frame of the vehicle is in the world
    Vec3 velocity;       ///< initial velocity of the vehicle

    /// A point of the vehicle's build frame, in the world before the impact.
    [[nodiscard]] Vec3 toWorld(const Vec3& local) const { return Quat::fromAxisAngle({0, 0, 1}, vehicleYaw).rotate(local) + vehicleOrigin; }
};

Scene buildScene(const Scenario& scenario);

std::string_view name(VehicleKind kind);
std::string_view name(ScenarioKind kind);
std::string_view name(SolverKind kind);
std::string_view name(ObstacleKind kind);

}  // namespace impactsim
