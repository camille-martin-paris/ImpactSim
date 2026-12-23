// SPDX-License-Identifier: Apache-2.0
// Crash test dummies: an articulated model of the Hybrid III 50th percentile male and of the Hybrid III children of six and
// of three years, their restraints and the injury criteria read from them.
//
// A dummy is fifteen rigid bodies joined at the neck, spine, shoulders, elbows, hips, knees and ankles. It rides in the
// passenger cell computed by the structural solver: the seat, the floor, the belt anchors, the steering wheel and the door
// move with the cell and with the intrusion measured on the mesh around them. The dummy does not act back on the
// structure, as on a sled.
export module impactsim.occupant;

import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;

export namespace impactsim {

enum class BodyPart : std::uint8_t {
    pelvis, lowerTorso, upperTorso, neck, head,
    upperArmLeft, forearmLeft, upperArmRight, forearmRight,
    thighLeft, shankLeft, footLeft, thighRight, shankRight, footRight,
};
inline constexpr std::size_t bodyCount = 15;

/// What a body looks like: an ellipsoid around its centre of gravity, in its own frame (Z along the segment).
struct BodyShape {
    std::string_view name;
    Vec3 halfExtent;
    double mass = 0;
};
/// The bodies of a dummy. Those of a child are those of the adult scaled: the trunk by the sitting height, the limbs by
/// their length, the head by its size, and the masses to those of the dummy.
[[nodiscard]] std::span<const BodyShape, bodyCount> dummyShapes(DummyKind kind = DummyKind::adult);

/// One instant of a dummy and of its restraints, for display.
struct OccupantFrame {
    std::array<Pose, bodyCount> bodies;
    std::array<Vec3f, 5> shoulderBelt{};  ///< upper anchor, shoulder, sternum, hip, buckle
    std::array<Vec3f, 4> lapBelt{};       ///< outboard anchor, the two sides of the pelvis, buckle
    Vec3f airbagCentre{};
    float airbagRadius = 0;               ///< 0 while folded
    DummyKind dummy = DummyKind::adult;
    std::array<Vec3f, 5> harness{};       ///< the second shoulder strap of the harness of a child seat
    std::array<Pose, 2> device;           ///< the cushion and the back of a booster or of a child seat
    std::array<Vec3f, 2> deviceHalf{};    ///< their half sizes; zero without one
};

/// Time histories, one sample every `period` seconds, unfiltered.
struct InjuryChannels {
    double period = 1e-4;
    std::vector<double> headAcceleration;   ///< g, resultant
    std::vector<double> chestAcceleration;  ///< g, resultant
    std::vector<double> neckAxialForce;     ///< N, tension positive
    std::vector<double> neckMoment;         ///< N m, flexion positive
    std::vector<double> femurLeft;          ///< N, compression positive
    std::vector<double> femurRight;
    std::vector<double> shoulderBeltForce;  ///< N
    std::vector<double> chestDeflection;    ///< m, estimated
    std::vector<double> airbagPressure;     ///< Pa above the atmosphere, in the frontal airbag
    std::vector<double> ejection;           ///< share of the mass of the dummy that is outside the vehicle, 0 to 1
    [[nodiscard]] std::size_t size() const { return headAcceleration.size(); }
};

/// The criteria of a frontal test, with the limits of FMVSS 208 for the 50th percentile male.
struct Injuries {
    double hic15 = 0;             ///< limit 700
    double hicStart = 0, hicEnd = 0;
    double headPeak = 0;          ///< g, CFC 1000
    double chestClip = 0;         ///< g sustained for 3 ms, CFC 180; limit 60
    double chestDeflection = 0;   ///< m, estimated from the loads on the chest; limit 0.063
    double femurLeft = 0;         ///< N, CFC 600; limit 10 000
    double femurRight = 0;
    double neckInjury = 0;        ///< Nij; limit 1
    double neckTension = 0;       ///< N
    double shoulderBeltPeak = 0;  ///< N
    double airbagPeak = 0;        ///< Pa above the atmosphere
    double ejection = 0;          ///< largest share of the mass of the dummy outside the vehicle: 1 is a complete ejection
    double ejectionEnd = 0;       ///< that share at the end
    double headRisk = 0;          ///< probability of an AIS 3+ injury
    double chestRisk = 0;
    double neckRisk = 0;
    double femurRisk = 0;         ///< AIS 2+
    double combinedRisk = 0;      ///< of at least one of them
};

struct InjuryLimits {
    static constexpr double hic15 = 700, chestClip = 60, chestDeflection = 0.063, femur = 10000, neckInjury = 1.0;
};

/// The limits of FMVSS 208 for a dummy, and the intercepts of its neck criterion.
struct DummyLimits {
    double hic15 = 700;
    double chestClip = 60;           ///< g
    double chestDeflection = 0.063;  ///< m
    double femur = 10000;            ///< N; 0 where the standard sets none
    double neckInjury = 1.0;
    double neckTension = 6806, neckCompression = 6160;  ///< N
    double neckFlexion = 310, neckExtension = 135;      ///< N m
};
[[nodiscard]] DummyLimits injuryLimits(DummyKind kind);

/// A dummy hit a pane hard enough to break it.
struct GlassStrike {
    std::size_t pane = 0;  ///< among the panes of the vehicle
    double time = 0;       ///< s
    Vec3 where;            ///< in the world, at that instant
    bool through = false;  ///< laminated glass torn: the dummy goes through
};

class Occupant {
public:
    /// The dummy of seat `seat` (0 the driver, 1 the front passenger, 2 and 3 the rear bench) of the vehicle of `scene`.
    Occupant(const Scene& scene, std::size_t seat, const OccupantSetup& setup);
    ~Occupant();
    Occupant(Occupant&&) noexcept;
    Occupant& operator=(Occupant&&) noexcept;

    /// Follows the structure up to the last of `frames`: one occupant frame for each of them. `paneBroken` tells when the
    /// structure broke each pane of the vehicle, or infinity: a tempered pane that is broken no longer holds the dummy.
    void follow(std::span<const Frame> frames, std::span<const float> paneBroken = {});
    /// The panes the dummy broke so far, in the order it broke them.
    [[nodiscard]] const std::vector<GlassStrike>& strikes() const;

    [[nodiscard]] const std::vector<OccupantFrame>& frames() const;
    [[nodiscard]] const InjuryChannels& channels() const;
    [[nodiscard]] Injuries injuries() const;
    [[nodiscard]] const OccupantSetup& setup() const;
    [[nodiscard]] DummyLimits limits() const;
    /// When the pretensioner and the airbag fired, s; negative if they did not.
    [[nodiscard]] double fireTime() const;

private:
    struct State;
    std::unique_ptr<State> state;
};

/// Probability of an AIS 3+ chest injury for a chest deflection in metres, of an AIS 3+ neck injury for a Nij, and of an
/// AIS 2+ femur injury for an axial force in newtons (risk curves of the NHTSA for the 50th percentile male). For a child,
/// the criteria are first brought to the scale of the adult by the ratio of the limits.
[[nodiscard]] double chestInjuryRisk(double deflection);
[[nodiscard]] double neckInjuryRisk(double nij);
[[nodiscard]] double femurInjuryRisk(double force);

}  // namespace impactsim
