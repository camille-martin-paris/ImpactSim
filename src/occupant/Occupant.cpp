// SPDX-License-Identifier: Apache-2.0
module impactsim.occupant;

import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;

namespace impactsim {

namespace {

constexpr double step = 2e-5;        // s, of the integration
constexpr int stepsPerSample = 5;    // a channel sample every 0.1 ms
constexpr int samplesPerFrame = 10;  // a frame every millisecond
constexpr double jointStiffness = 1.5e6;  // N/m, holding the two halves of a joint together

// Segment masses and sizes after the Hybrid III 50th percentile male (77.7 kg).
constexpr std::array<BodyShape, bodyCount> shapes{{
    {"pelvis", {0.12, 0.17, 0.10}, 15.0},
    {"lowerTorso", {0.11, 0.15, 0.09}, 8.04},
    {"upperTorso", {0.115, 0.18, 0.16}, 17.19},
    {"neck", {0.055, 0.055, 0.06}, 1.54},
    {"head", {0.098, 0.078, 0.11}, 4.54},
    {"upperArmLeft", {0.05, 0.05, 0.15}, 2.0},
    {"forearmLeft", {0.04, 0.04, 0.20}, 2.27},
    {"upperArmRight", {0.05, 0.05, 0.15}, 2.0},
    {"forearmRight", {0.04, 0.04, 0.20}, 2.27},
    {"thighLeft", {0.075, 0.075, 0.235}, 5.99},
    {"shankLeft", {0.055, 0.055, 0.225}, 4.28},
    {"footLeft", {0.13, 0.05, 0.04}, 1.16},
    {"thighRight", {0.075, 0.075, 0.235}, 5.99},
    {"shankRight", {0.055, 0.055, 0.225}, 4.28},
    {"footRight", {0.13, 0.05, 0.04}, 1.16},
}};

constexpr std::size_t index(BodyPart part) { return static_cast<std::size_t>(part); }
constexpr Vec3 scale(const Vec3& a, const Vec3& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }

struct Joint {
    BodyPart parent, child;
    Vec3 parentAnchor, childAnchor;
    Vec3 stiffness;  ///< N m/rad about the parent's X (side bending), Y (flexion), Z (twist)
    double damping;  ///< N m s/rad
    Vec3 low, high;  ///< range of motion from the seated posture, rad
    double stop;     ///< N m/rad beyond the range
};

constexpr Joint limb(BodyPart parent, BodyPart child, Vec3 parentAnchor, Vec3 childAnchor, Vec3 stiffness, double damping, Vec3 range, double stop) {
    return {parent, child, parentAnchor, childAnchor, stiffness, damping, range * -1.0, range, stop};
}

/// How a dummy compares with the adult: its trunk, its limbs, its head, and its mass.
struct Build {
    double trunk = 1, limb = 1, head = 1;
    double mass = 77.7, headMass = 4.54;
    double lift = 0;     ///< of the cushion it sits on, m: a booster, a child seat
    double forward = 0;  ///< of the back it leans on, m: the shell of a child seat
};
constexpr Build buildOf(DummyKind kind) {
    switch (kind) {
    case DummyKind::adult: break;
    // Hybrid III six-year-old: 23.4 kg, 635 mm sitting; on a booster cushion.
    case DummyKind::child6: return {0.72, 0.62, 0.92, 23.4, 3.47, 0.10, 0.0};
    // Hybrid III three-year-old: 16.2 kg, 546 mm sitting; in a seat with a shell.
    case DummyKind::child3: return {0.62, 0.50, 0.88, 16.2, 2.72, 0.10, 0.07};
    }
    return {};
}
constexpr double factorOf(const Build& build, std::size_t body) {
    return body == index(BodyPart::head) ? build.head : body <= index(BodyPart::neck) ? build.trunk : build.limb;
}
constexpr std::array<BodyShape, bodyCount> shapesOf(DummyKind kind) {
    const Build build = buildOf(kind);
    std::array<BodyShape, bodyCount> result = shapes;
    for (std::size_t i = 0; i < bodyCount; ++i) {
        const double factor = factorOf(build, i);
        result[i].halfExtent = shapes[i].halfExtent * factor;
        result[i].mass = i == index(BodyPart::head) ? build.headMass : shapes[i].mass * (build.mass - build.headMass) / (77.7 - 4.54);
    }
    return result;
}
constexpr std::array<std::array<BodyShape, bodyCount>, dummyKindCount> everyShape{shapesOf(DummyKind::adult), shapesOf(DummyKind::child6),
                                                                                    shapesOf(DummyKind::child3)};

std::array<Joint, 14> makeJoints(DummyKind kind = DummyKind::adult) {
    using enum BodyPart;
    std::array<Joint, 14> joints{{
        limb(pelvis, lowerTorso, {0, 0, 0.08}, {0, 0, -0.09}, {400, 250, 300}, 15, {0.5, 0.6, 0.5}, 2500),
        limb(lowerTorso, upperTorso, {0, 0, 0.09}, {0, 0, -0.15}, {600, 400, 400}, 20, {0.4, 0.5, 0.4}, 3000),
        limb(upperTorso, neck, {0, 0, 0.16}, {0, 0, -0.06}, {150, 120, 100}, 4, {0.6, 0.7, 0.6}, 600),
        limb(neck, head, {0, 0, 0.06}, {-0.015, 0, -0.055}, {120, 60, 60}, 2.5, {0.6, 0.8, 0.7}, 500),
        limb(upperTorso, upperArmLeft, {0, 0.19, 0.10}, {0, 0, 0.145}, {5, 5, 5}, 1.5, {2.0, 2.5, 1.5}, 300),
        {upperArmLeft, forearmLeft, {0, 0, -0.145}, {0, 0, 0.17}, {300, 1, 300}, 1.0, {-0.1, -0.9, -0.1}, {0.1, 1.35, 0.1}, 400},
        limb(upperTorso, upperArmRight, {0, -0.19, 0.10}, {0, 0, 0.145}, {5, 5, 5}, 1.5, {2.0, 2.5, 1.5}, 300),
        {upperArmRight, forearmRight, {0, 0, -0.145}, {0, 0, 0.17}, {300, 1, 300}, 1.0, {-0.1, -0.9, -0.1}, {0.1, 1.35, 0.1}, 400},
        limb(pelvis, thighLeft, {0, 0.09, 0}, {0, 0, 0.215}, {40, 10, 40}, 4, {0.6, 1.0, 0.6}, 800),
        {thighLeft, shankLeft, {0, 0, -0.215}, {0, 0, 0.21}, {500, 2, 500}, 2, {-0.1, -0.95, -0.1}, {0.1, 1.3, 0.1}, 800},
        limb(shankLeft, footLeft, {0, 0, -0.21}, {-0.06, 0, 0.035}, {60, 20, 60}, 1, {0.6, 0.6, 0.6}, 300),
        limb(pelvis, thighRight, {0, -0.09, 0}, {0, 0, 0.215}, {40, 10, 40}, 4, {0.6, 1.0, 0.6}, 800),
        {thighRight, shankRight, {0, 0, -0.215}, {0, 0, 0.21}, {500, 2, 500}, 2, {-0.1, -0.95, -0.1}, {0.1, 1.3, 0.1}, 800},
        limb(shankRight, footRight, {0, 0, -0.21}, {-0.06, 0, 0.035}, {60, 20, 60}, 1, {0.6, 0.6, 0.6}, 300),
    }};
    // A smaller dummy has its joints where its bodies end, and their stiffness follows its weight and its size.
    const Build build = buildOf(kind);
    const double moment = build.mass / 77.7 * build.trunk;
    for (Joint& joint : joints) {
        joint.parentAnchor = joint.parentAnchor * factorOf(build, index(joint.parent));
        joint.childAnchor = joint.childAnchor * factorOf(build, index(joint.child));
        joint.stiffness = joint.stiffness * moment;
        joint.damping *= moment;
        joint.stop *= moment;
    }
    return joints;
}
constexpr std::size_t upperNeckJoint = 3, kneeLeftJoint = 9, kneeRightJoint = 12;

struct Body {
    Vec3 x, v, w;  ///< position of the centre of gravity, velocity, angular velocity
    Quat q;
    double mass = 1;
    Vec3 inertia;  ///< principal moments, in the body frame
    Vec3 force, torque;

    [[nodiscard]] Vec3 point(const Vec3& local) const { return x + q.rotate(local); }
    [[nodiscard]] Vec3 pointVelocity(const Vec3& world) const { return v + cross(w, world - x); }
    void push(const Vec3& f, const Vec3& at) {
        force += f;
        torque += cross(at - x, f);
    }
};

/// A plane fixed to the passenger cell, in the frame of the cell before the impact.
struct Plane {
    Vec3 point, normal;
};

/// An opening of the body that a pane closes, in the frame of the passenger cell before the impact.
struct Opening {
    std::size_t pane = ~std::size_t{0};  ///< among the panes of the vehicle; none if there is no such pane
    Vec3 centre, outward, across, up;
    double halfAcross = 0, halfUp = 0;
    double brokenByDummy = 1e30;  ///< when the dummy broke the glass, s
    double torn = 1e30;           ///< when it went through laminated glass, s
    Vec3 tornAt;                  ///< where, in the plane of the opening

    [[nodiscard]] bool present() const { return pane != ~std::size_t{0}; }
    /// Whether a point of the cell faces the opening, within `margin` of its edges.
    [[nodiscard]] bool faces(const Vec3& inCell, double margin = 0) const {
        const Vec3 d = inCell - centre;
        return std::abs(dot(d, across)) < halfAcross - margin && std::abs(dot(d, up)) < halfUp - margin;
    }
};

/// A belt: webbing from one anchor to another over points of the dummy, sliding freely on them.
struct Belt {
    Vec3 from, to;  ///< anchors, in the frame of the passenger cell before the impact
    std::vector<std::pair<BodyPart, Vec3>> over;
    double length = 0;  ///< of the webbing, unloaded
    double before = 0;  ///< length of the path at the previous step
};

/// Where the passenger cell is during one step, between two frames of the structure.
struct Motion {
    Pose from, to;
    Vec3 position;
    Quat rotation;

    void at(double s) {
        position = from.position + (to.position - from.position) * s;
        rotation = nlerp(from.rotation, to.rotation, s);
    }
    [[nodiscard]] Vec3 world(const Vec3& initial) const { return rotation.rotate(initial) + position; }
    [[nodiscard]] Vec3 initial(const Vec3& world) const { return rotation.inverseRotate(world - position); }
    [[nodiscard]] Vec3 velocity(const Vec3& initial) const {
        return (to.rotation.rotate(initial) + to.position - from.rotation.rotate(initial) - from.position) / Simulation::frameInterval;
    }
};

/// Mean of a set of nodes of a frame, in the frame of the passenger cell before the impact.
Vec3 meanInCell(const Frame& frame, std::span<const std::uint32_t> nodes) {
    Vec3 sum;
    for (const std::uint32_t node : nodes)
        sum += Vec3(frame.positions[node]);
    return frame.cabin.rotation.inverseRotate(sum / static_cast<double>(nodes.size()) - frame.cabin.position);
}

std::vector<std::uint32_t> nearestNodes(const Mesh& mesh, const Vec3& target, std::size_t count) {
    std::vector<std::uint32_t> order;
    for (std::uint32_t node = 0; node < mesh.nodes.size(); ++node)
        if (!(mesh.flags[node] & nodeWheel))
            order.push_back(node);
    count = std::min(count, order.size());
    std::ranges::partial_sort(order, order.begin() + static_cast<std::ptrdiff_t>(count), {},
                              [&](std::uint32_t node) { return lengthSquared(mesh.nodes[node] - target); });
    order.resize(count);
    return order;
}

}  // namespace

std::span<const BodyShape, bodyCount> dummyShapes(DummyKind kind) {
    return everyShape[static_cast<std::size_t>(std::clamp(static_cast<int>(kind), 0, dummyKindCount - 1))];
}

DummyLimits injuryLimits(DummyKind kind) {
    switch (kind) {
    case DummyKind::adult: break;
    case DummyKind::child6: return {700, 60, 0.040, 0, 1.0, 2800, 2800, 93, 37};
    case DummyKind::child3: return {570, 55, 0.034, 0, 1.0, 2120, 2120, 68, 27};
    }
    return {};
}

double chestInjuryRisk(double deflection) {
    const double millimetres = std::max(0.0, deflection * 1000);
    return 1.0 / (1.0 + std::exp(10.5456 - 1.568 * std::pow(millimetres, 0.4612)));
}
double neckInjuryRisk(double nij) {
    return 1.0 / (1.0 + std::exp(3.2269 - 1.9688 * nij));
}
double femurInjuryRisk(double force) {
    return 1.0 / (1.0 + std::exp(5.7949 - 0.5196 * force / 1000));
}

struct Occupant::State {
    OccupantSetup setup;
    Seat seat;
    std::array<Body, bodyCount> bodies;
    DummyKind dummy = DummyKind::adult;
    Build build;
    std::array<BodyShape, bodyCount> sized = shapes;
    std::array<double, bodyCount> size{};  ///< of each body, relative to that of the adult
    std::array<Joint, 14> joints = makeJoints();
    std::optional<Belt> harness;   ///< the second shoulder strap of a child seat
    Vec3 seatPoint;                ///< the hip point of the seat; `hPoint` is that of the dummy
    std::array<Pose, 2> device;    ///< the booster or the child seat, in the frame of the cell: its cushion, its back
    std::array<Vec3, 2> deviceHalf{};
    double frontTop = 0;           ///< height above the hip point of the seat up to which something stands in front of the torso
    Vec3 upward{0, 0, 1};          ///< the vertical of the vehicle
    double cushionReach = 0.40;    ///< how far the cushion goes in front of the hip point, m
    // A smaller body is softer, gives way under less, and needs less to be slowed.
    double softStiffness = 1, softPlateau = 1, softDamping = 1;
    /// What the chest gives under a belt and under a spread load, m/N. The chest of a child dummy is softer, but in sled
    /// tests of the six-year-old on a booster it gives about as much per kilonewton of belt as that of the adult.
    static constexpr double ribsBelt = 0.007e-3, ribsSpread = 0.003e-3;

    /// A radius or a point given for the adult, at the scale of this dummy.
    [[nodiscard]] double r(BodyPart part, double adult) const { return adult * size[index(part)]; }
    [[nodiscard]] Vec3 at(BodyPart part, const Vec3& adult) const { return adult * size[index(part)]; }
    std::array<Quat, 14> restRotation;
    std::array<double, 14> jointDamping{};
    std::vector<OccupantFrame> frames;
    InjuryChannels channels;

    // The vehicle around the dummy, in the frame of the passenger cell before the impact.
    Vec3 forward, left;
    Vec3 hPoint;
    Plane cushion, seatBack, floor, toePan, bolster, dashboard, door, windscreen, roof;
    Opening sideWindow, frontWindow;
    std::span<const float> paneBroken;  ///< when the structure broke each pane
    std::vector<GlassStrike> strikes;
    std::optional<Obstacle> obstacle;   ///< what the vehicle hits, which a body that left the vehicle can meet too
    double outsideNow = 0, outside = 0; ///< share of the mass outside, at this step and summed over a sample
    std::array<bool, bodyCount> wasOutside{};
    static constexpr double sideGlassStrength = 2000, windscreenCrack = 1500, windscreenStroke = 0.14, holeRadius = 0.24;
    Belt shoulderBelt, lapBelt;
    Vec3 wheel, airbagBase, dRing, buckle, lapAnchor;
    std::vector<std::uint32_t> toeNodes, doorNodes;
    Vec3 toeReference, doorReference;
    double toeFrom = 0, toeTo = 0, doorFrom = 0, doorTo = 0;  ///< intrusion at the two frames around the step, m
    double toeNow = 0, doorNow = 0;

    // Restraints.
    double payout = 0;
    double fired = -1, sideFired = -1;
    // The frontal airbag: the gas it holds, the volume the bodies take from it, its pressure above the atmosphere.
    double bagMass = 0, bagIntrusion = 0, bagGauge = 0, bagRadiusNow = 0, bagPressure = 0;
    Vec3 startVelocity;
    double time = 0;
    std::size_t followed = 0;

    // Sums over the steps of one sample.
    Vec3 headVelocityBefore, chestVelocityBefore;
    double neckAxial = 0, neckMoment = 0, femurL = 0, femurR = 0, beltForce = 0, chestLoad = 0;
    // Loads of the current step.
    double shoulderTension = 0, distributedChestLoad = 0;
    std::array<Vec3, 2> kneeContact{};

    Body& body(BodyPart part) { return bodies[index(part)]; }

    void pose(const Scene& scene, std::size_t seatIndex) {
        using enum BodyPart;
        // The axes of the vehicle as it stands: turned, and with its nose lifted or dropped.
        const Quat yaw = scene.attitude;
        forward = yaw.rotate({1, 0, 0});
        left = yaw.rotate({0, 1, 0});
        upward = yaw.rotate({0, 0, 1});
        const Vec3 up = upward;
        dummy = setup.dummy;
        build = buildOf(dummy);
        sized = everyShape[static_cast<std::size_t>(dummy)];
        joints = makeJoints(dummy);
        for (std::size_t i = 0; i < bodyCount; ++i)
            size[i] = factorOf(build, i);
        softStiffness = build.trunk;
        softPlateau = build.trunk * build.trunk;
        softDamping = std::sqrt(build.mass / 77.7 * build.trunk);
        cushionReach = dummy == DummyKind::adult ? 0.40 : 0.30;
        // A child sits on a cushion that lifts it, and its smaller pelvis rests lower and further back than an adult's.
        seatPoint = scene.toWorld(seat.hPoint);
        // Its back is against the seat of the vehicle, or against the shell of its own seat.
        const double raised = build.lift - 0.125 * (1 - build.trunk);
        hPoint = seatPoint + up * raised +
                 forward * ((build.forward - raised * std::sin(seat.backAngle)) / std::cos(seat.backAngle) - 0.125 * (1 - build.trunk));
        const bool driver = seatIndex == 0;
        const double seatHeight = seat.hPoint.z - seat.floorZ + hPoint.z - seatPoint.z;
        const double rise = degrees(8);
        // The legs of a child do not reach the floor: they hang.
        const double drop = std::asin(std::clamp((seatHeight - 0.09 * build.limb + 0.43 * build.limb * std::sin(rise)) / (0.42 * build.limb), 0.2,
                                                 dummy == DummyKind::adult ? 0.98 : 1.0));
        std::array<double, bodyCount> pitch{};
        pitch[index(pelvis)] = pitch[index(lowerTorso)] = pitch[index(upperTorso)] = -seat.backAngle;
        pitch[index(neck)] = -0.5 * seat.backAngle;
        pitch[index(head)] = 0;
        pitch[index(upperArmLeft)] = pitch[index(upperArmRight)] = driver ? degrees(-30) : degrees(-15);
        pitch[index(forearmLeft)] = pitch[index(forearmRight)] = driver ? degrees(-110) : degrees(-75);
        pitch[index(thighLeft)] = pitch[index(thighRight)] = -(pi / 2 + rise);
        pitch[index(shankLeft)] = pitch[index(shankRight)] = -(pi / 2 - drop);
        pitch[index(footLeft)] = pitch[index(footRight)] = degrees(-30);
        for (std::size_t i = 0; i < bodyCount; ++i) {
            Body& b = bodies[i];
            b.q = yaw * Quat::fromAxisAngle({0, 1, 0}, pitch[i]);
            b.mass = sized[i].mass;
            const Vec3 h = sized[i].halfExtent;
            b.inertia = Vec3{h.y * h.y + h.z * h.z, h.x * h.x + h.z * h.z, h.x * h.x + h.y * h.y} * (b.mass / 5);
            b.v = scene.velocity;
        }
        body(pelvis).x = hPoint;
        for (std::size_t j = 0; j < joints.size(); ++j) {
            const Joint& joint = joints[j];
            const Body& parent = body(joint.parent);
            Body& child = body(joint.child);
            child.x = parent.point(joint.parentAnchor) - child.q.rotate(joint.childAnchor);
            restRotation[j] = parent.q.conjugate() * child.q;
            const double reduced = parent.mass * child.mass / (parent.mass + child.mass);
            jointDamping[j] = 2 * 0.5 * std::sqrt(jointStiffness * reduced);
        }
        startVelocity = scene.velocity;
        headVelocityBefore = chestVelocityBefore = scene.velocity;

        const auto local = [&](const Vec3& p) { return scene.toWorld(p); };
        // The cushion rises towards the front; the pelvis rests in it by a centimetre, less under the weight of a child.
        const double tilt = degrees(12);
        const double sink = 0.01 * build.mass / 77.7 / softStiffness;
        cushion = {hPoint - up * (r(pelvis, 0.125) - sink), forward * -std::sin(tilt) + up * std::cos(tilt)};
        seatBack = {hPoint - forward * (r(pelvis, 0.125) + 0.01), forward * std::cos(seat.backAngle) + up * std::sin(seat.backAngle)};
        // What lies between the child and the seat of the vehicle: a booster cushion, and for the youngest a shell behind.
        const Quat flat = yaw * Quat::fromAxisAngle({0, 1, 0}, -tilt), leaning = yaw * Quat::fromAxisAngle({0, 1, 0}, -seat.backAngle);
        const double thick = dot(cushion.point - (seatPoint - up * 0.115), cushion.normal);
        if (thick > 0.01) {
            deviceHalf[0] = {0.19, 0.18, thick / 2};
            device[0] = {cushion.point + flat.rotate({0.07, 0, -thick / 2}), flat};
        }
        const double behind = dot(seatBack.point - (seatPoint - forward * 0.135), seatBack.normal);
        if (build.forward > 0) {
            deviceHalf[1] = {behind / 2, 0.19, 0.30};
            device[1] = {seatBack.point + leaning.rotate({-behind / 2, 0, 0.20}), leaning};
        }
        floor = {local({seat.hPoint.x, seat.hPoint.y, seat.floorZ}), up};
        toePan = {local({seat.toePanX, seat.hPoint.y, seat.floorZ}), normalized(forward * -0.94 + up * 0.34)};
        bolster = {local({seat.kneeBolsterX, seat.hPoint.y, seat.hPoint.z}), forward * -1.0};
        dashboard = {local({seat.kneeBolsterX + 0.10, seat.hPoint.y, seat.hPoint.z}), forward * -1.0};
        wheel = local(seat.steeringWheel);
        airbagBase = seat.hasSteeringWheel ? wheel : local({seat.kneeBolsterX + 0.08, seat.hPoint.y, seat.hPoint.z + 0.40});
        dRing = local(seat.dRing);
        buckle = local(seat.buckle);
        lapAnchor = local(seat.lapAnchor);

        const Mesh& mesh = scene.vehicle.mesh;
        toeNodes = nearestNodes(mesh, local({seat.toePanX + 0.05, seat.hPoint.y, seat.floorZ + 0.20}), 6);
        doorNodes = nearestNodes(mesh, local({seat.hPoint.x + 0.10, seat.side * scene.vehicle.spec.width / 2, seat.hPoint.z + 0.15}), 8);
        toeReference = doorReference = {};
        for (const std::uint32_t node : toeNodes)
            toeReference += mesh.nodes[node] / static_cast<double>(toeNodes.size());
        for (const std::uint32_t node : doorNodes)
            doorReference += mesh.nodes[node] / static_cast<double>(doorNodes.size());
        // The trim of the door stands some centimetres inside the outer skin.
        door = {doorReference - left * (seat.side * 0.09), left * -seat.side};

        // The windscreen, from the cowl to the roof, facing the occupants.
        const VehicleSpec& spec = scene.vehicle.spec;
        const double glassRise = spec.height - spec.hoodHeight;
        windscreen = {local({scene.vehicle.cowlX, seat.hPoint.y, spec.hoodHeight}), normalized(forward * -glassRise - up * spec.windscreenRun)};

        roof = {local({seat.hPoint.x, seat.hPoint.y, spec.height - 0.05}), up * -1.0};
        // In front of a rear seat stands the back of a front seat, up to its head restraint.
        frontTop = seat.row == 0 ? dot(windscreen.point - seatPoint, up) + 0.08 : 0.72;
        // The openings beside and in front of the seat.
        const auto opening = [&](PaneKind kind) {
            Opening result;
            for (std::size_t p = 0; p < scene.vehicle.panes.size(); ++p) {
                const Pane& pane = scene.vehicle.panes[p];
                if (pane.kind != kind)
                    continue;
                result.pane = p;
                result.centre = local(pane.centre);
                result.outward = yaw.rotate(pane.outward);
                result.across = yaw.rotate(pane.across);
                result.up = yaw.rotate(pane.up);
                result.halfAcross = pane.halfAcross;
                result.halfUp = pane.halfUp;
            }
            return result;
        };
        sideWindow = opening(seat.row == 0 ? (seat.side > 0 ? PaneKind::frontLeft : PaneKind::frontRight)
                                           : (seat.side > 0 ? PaneKind::rearLeft : PaneKind::rearRight));
        frontWindow = opening(PaneKind::windscreen);
        if (!scene.opponent)
            obstacle = scene.obstacle;

        const Motion rest{{}, {}, {}, Quat{1, 0, 0, 0}};
        if (dummy == DummyKind::child3) {
            // The harness of a child seat: a strap over each shoulder down to the buckle between the legs, and one across
            // the hips, all held by the shell, which is fixed to the vehicle.
            const Vec3 crotch = body(pelvis).point(at(pelvis, {0.13, 0, -0.10}));
            const auto strap = [&](double side) {
                const Vec3 shoulder = body(upperTorso).point(at(upperTorso, {0.0, side * 0.09, 0.15}));
                return Belt{shoulder - forward * (r(upperTorso, 0.115) + 0.03), crotch,
                            {{upperTorso, at(upperTorso, {0.07, side * 0.09, 0.14})}, {upperTorso, at(upperTorso, {0.125, side * 0.06, 0.0})}, {pelvis, at(pelvis, {0.125, side * 0.03, 0.0})}}};
            };
            shoulderBelt = strap(1);
            harness = strap(-1);
            const Vec3 hip = hPoint - up * r(pelvis, 0.07) - forward * r(pelvis, 0.03);
            lapBelt = {hip + left * r(pelvis, 0.19), hip - left * r(pelvis, 0.19), {{pelvis, at(pelvis, {0.12, 0.14, 0.03})}, {pelvis, at(pelvis, {0.12, -0.14, 0.03})}}};
        } else {
            // The belt of the vehicle, which a booster cushion brings onto the shoulder and the hips of a child.
            shoulderBelt = {dRing, buckle, {{upperTorso, at(upperTorso, {0.06, seat.side * 0.15, 0.13})}, {upperTorso, at(upperTorso, {0.125, 0, 0.0})}, {pelvis, at(pelvis, {0.11, -seat.side * 0.15, 0.02})}}};
            lapBelt = {lapAnchor, buckle, {{pelvis, at(pelvis, {0.12, seat.side * 0.14, 0.03})}, {pelvis, at(pelvis, {0.12, -seat.side * 0.14, 0.03})}}};
        }
        for (Belt* belt : {&shoulderBelt, &lapBelt, harness ? &*harness : nullptr})
            if (belt) {
                belt->before = pathLength(*belt, rest);
                belt->length = belt->before + (harness ? 0.01 : 0.02);
            }
    }

    [[nodiscard]] std::vector<Vec3> path(const Belt& belt, const Motion& motion) const {
        std::vector<Vec3> points{motion.world(belt.from)};
        for (const auto& [part, local] : belt.over)
            points.push_back(bodies[index(part)].point(local));
        points.push_back(motion.world(belt.to));
        return points;
    }
    [[nodiscard]] double pathLength(const Belt& belt, const Motion& motion) const {
        const std::vector<Vec3> points = path(belt, motion);
        double sum = 0;
        for (std::size_t i = 1; i < points.size(); ++i)
            sum += impactsim::length(points[i] - points[i - 1]);
        return sum;
    }
    /// Tension of a belt whose unloaded length is `slackLength`, applied to the bodies it runs over.
    double pull(Belt& belt, const Motion& motion, double slackLength, double limit, double* paidOut) {
        constexpr double webbing = 130e3;  // N per unit of strain
        const std::vector<Vec3> points = path(belt, motion);
        double l = 0;
        for (std::size_t i = 1; i < points.size(); ++i)
            l += impactsim::length(points[i] - points[i - 1]);
        const double stiffness = webbing / belt.length;
        double tension = stiffness * (l - slackLength) + 300 * (l - belt.before) / step;
        belt.before = l;
        if (tension > limit) {
            // A load limiter pays webbing out to hold the tension.
            if (paidOut)
                *paidOut += (tension - limit) / stiffness;
            tension = limit;
        }
        if (tension <= 0)
            return 0;
        for (std::size_t i = 0; i < belt.over.size(); ++i) {
            const Vec3& p = points[i + 1];
            bodies[index(belt.over[i].first)].push((normalized(points[i] - p) + normalized(points[i + 2] - p)) * tension, p);
        }
        return tension;
    }

    [[nodiscard]] double inflation(double sinceFire, double fillTime) const { return smoothstep(0.0, fillTime, sinceFire); }

    OccupantFrame snapshot(const Motion& motion) const {
        OccupantFrame frame;
        for (std::size_t i = 0; i < bodyCount; ++i)
            frame.bodies[i] = {bodies[i].x, bodies[i].q};
        frame.dummy = dummy;
        for (std::size_t i = 0; i < device.size(); ++i) {
            frame.device[i] = {motion.world(device[i].position), motion.rotation * device[i].rotation};
            frame.deviceHalf[i] = Vec3f(deviceHalf[i]);
        }
        if (setup.belted) {
            const std::vector<Vec3> shoulder = path(shoulderBelt, motion), lap = path(lapBelt, motion);
            for (std::size_t i = 0; i < frame.shoulderBelt.size(); ++i)
                frame.shoulderBelt[i] = Vec3f(shoulder[i]);
            for (std::size_t i = 0; i < frame.lapBelt.size(); ++i)
                frame.lapBelt[i] = Vec3f(lap[i]);
            if (harness) {
                const std::vector<Vec3> other = path(*harness, motion);
                for (std::size_t i = 0; i < frame.harness.size(); ++i)
                    frame.harness[i] = Vec3f(other[i]);
            }
        }
        if (setup.airbag && fired >= 0 && time >= fired && bagRadiusNow > 0) {
            frame.airbagRadius = static_cast<float>(bagRadiusNow);
            frame.airbagCentre = Vec3f(motion.world(bagCentre(bagRadiusNow)));
        }
        return frame;
    }

    // The frontal airbag is a volume of gas: an inflator fills it, vents empty it, and what the occupant takes of its volume
    // raises its pressure. The gas is taken at a constant temperature, and the bag as a ball that the gas rounds out.
    [[nodiscard]] double bagFull() const { return seat.hasSteeringWheel ? 0.30 : 0.38; }             ///< radius when full, m
    [[nodiscard]] double bagVolume() const { return seat.hasSteeringWheel ? 0.060 : 0.120; }         ///< m3
    [[nodiscard]] double bagFill() const { return seat.hasSteeringWheel ? 0.025 : 0.035; }           ///< burn time of the inflator, s
    [[nodiscard]] double bagVent() const { return seat.hasSteeringWheel ? 1.4e-3 : 2.6e-3; }         ///< area of the vents, m2
    static constexpr double atmosphere = 101325, gasConstant = 297, gasTemperature = 400, ventDischarge = 0.6;

    /// Volume common to two balls whose centres are `distance` apart, and the area of the disc where they meet.
    static std::pair<double, double> lens(double a, double b, double distance) {
        if (distance >= a + b)
            return {0, 0};
        const double smaller = std::min(a, b);
        if (distance <= std::abs(a - b))
            return {4.0 / 3.0 * pi * smaller * smaller * smaller, pi * smaller * smaller};
        const double overlap = a + b - distance;
        const double volume = pi * overlap * overlap * (distance * distance + 2 * distance * (a + b) - 3 * (a - b) * (a - b)) / (12 * distance);
        const double along = (distance * distance - b * b + a * a) / (2 * distance);
        return {volume, std::min(pi * std::max(0.0, a * a - along * along), pi * smaller * smaller)};
    }

    /// One step of the frontal airbag: fills it, presses it on the bodies that are in it, and lets it vent.
    void applyAirbag(const Motion& motion) {
        using enum BodyPart;
        const double since = time - fired;
        const double full = bagVolume();
        if (since < bagFill())
            // Enough gas to hold the full bag a quarter of an atmosphere above the air around it, were it closed.
            bagMass += 1.25 * atmosphere * full / (gasConstant * gasTemperature) * pi / (2 * bagFill()) * std::sin(pi * since / bagFill()) * step;
        // What the fabric encloses: the gas at the pressure of the air around it and the bodies in it, up to the full bag.
        const double loose = bagMass * gasConstant * gasTemperature / atmosphere;
        const double shape = std::clamp(loose + bagIntrusion, 1e-4 * full, full);
        const double radius = bagFull() * std::cbrt(shape / full);
        bagRadiusNow = radius;
        const Vec3 centre = motion.world(bagCentre(radius));
        const Vec3 axis = motion.rotation.rotate(forward * -1.0);
        struct Touch {
            Body* body;
            Vec3 at;
            double area;
        };
        std::array<Touch, 3> touches{};
        std::size_t count = 0;
        double intrusion = 0;
        for (const auto& [part, local, ballRadius] : {std::tuple{upperTorso, at(upperTorso, {0.02, 0, 0}), r(upperTorso, 0.13)}, std::tuple{head, Vec3{}, r(head, 0.095)},
                                                      std::tuple{lowerTorso, Vec3{}, r(lowerTorso, 0.115)}}) {
            Body& b = body(part);
            const Vec3 at = b.point(local);
            const auto [volume, area] = lens(radius, ballRadius, length(at - centre));
            if (volume <= 0)
                continue;
            intrusion += volume;
            touches[count++] = {&b, at, area};
        }
        bagIntrusion = intrusion;
        // The gas has the room the bodies leave it. With room to spare the fabric is slack and presses on nothing.
        const double room = std::max(shape - intrusion, 0.05 * full);
        const double absolute = std::max(atmosphere, bagMass * gasConstant * gasTemperature / room);
        bagGauge = std::min(absolute - atmosphere, 250e3);
        for (std::size_t i = 0; i < count; ++i) {
            // A bag is a wide cushion: it pushes along its axis, and a head does not slide off it as off a ball.
            const double force = bagGauge * touches[i].area;
            touches[i].body->push(axis * force, touches[i].at);
            if (touches[i].body == &body(upperTorso))
                distributedChestLoad += force;
        }
        if (bagGauge > 0) {
            const double density = (atmosphere + bagGauge) / (gasConstant * gasTemperature);
            bagMass = std::max(0.0, bagMass - ventDischarge * bagVent() * std::sqrt(2 * density * bagGauge) * step);
        }
    }
    [[nodiscard]] Vec3 bagCentre(double radius) const {
        return airbagBase + forward * (0.5 * intrusionOfWheel()) - forward * (0.75 * radius) + Vec3{0, 0, seat.hasSteeringWheel ? 0.0 : 0.05};
    }
    [[nodiscard]] double intrusionOfWheel() const { return toeNow; }

    /// Force of a plane of the vehicle on a sphere of a body: a spring with a plateau, a damper and friction.
    void planeContact(const Motion& motion, Body& b, const Vec3& localCentre, double radius, const Plane& plane, double stiffness, double plateau,
                      double damping, double friction, Vec3* total = nullptr) {
        const Vec3 centre = b.point(localCentre);
        const Vec3 inCell = motion.initial(centre);
        const double penetration = radius - dot(inCell - plane.point, plane.normal);
        if (penetration <= 0)
            return;
        const Vec3 relative = motion.rotation.inverseRotate(b.pointVelocity(centre) - motion.velocity(inCell));
        const double closing = -dot(relative, plane.normal);
        double normal = softStiffness * stiffness * penetration;
        if (normal > softPlateau * plateau)
            normal = softPlateau * plateau + 0.15 * (normal - softPlateau * plateau);
        normal = std::max(0.0, normal + softDamping * damping * closing);
        const Vec3 sliding = relative + plane.normal * closing;
        const Vec3 force = plane.normal * normal - sliding * (friction * normal / std::max(length(sliding), 0.1));
        const Vec3 inWorld = motion.rotation.rotate(force);
        b.push(inWorld, centre);
        if (total)
            *total += inWorld;
    }

    /// Force of a sphere of the vehicle (the hub of the wheel) on a sphere of a body. Returns its magnitude.
    double sphereContact(const Motion& motion, Body& b, const Vec3& localCentre, double radius, const Vec3& other, double otherRadius, double stiffness,
                         double plateau, double damping) {
        const Vec3 centre = b.point(localCentre);
        const Vec3 otherCentre = motion.world(other);
        const Vec3 d = centre - otherCentre;
        const double distance = length(d);
        const double overlap = radius + otherRadius - distance;
        if (overlap <= 0 || distance < 1e-6)
            return 0;
        const Vec3 normal = d / distance;
        const double closing = -dot(b.pointVelocity(centre) - motion.velocity(other), normal);
        double force = softStiffness * stiffness * overlap;
        if (force > softPlateau * plateau)
            force = softPlateau * plateau + 0.15 * (force - softPlateau * plateau);
        force = std::max(0.0, force + softDamping * damping * closing);
        b.push(normal * force, centre);
        return force;
    }

    void applyJoints() {
        for (std::size_t j = 0; j < joints.size(); ++j) {
            const Joint& joint = joints[j];
            Body& parent = body(joint.parent);
            Body& child = body(joint.child);
            // The two halves of the joint are held together by a stiff spring and a damper.
            const Vec3 a = parent.point(joint.parentAnchor), b = child.point(joint.childAnchor);
            const Vec3 pull = (a - b) * jointStiffness + (parent.pointVelocity(a) - child.pointVelocity(b)) * jointDamping[j];
            child.push(pull, b);
            parent.push(pull * -1.0, a);
            // The rotation away from the seated posture, in the frame of the parent.
            const Quat deviation = (parent.q.conjugate() * child.q) * restRotation[j].conjugate();
            const Vec3 angle = deviation.rotationVector();
            Vec3 moment = scale(joint.stiffness, angle) * -1.0;
            for (const auto axis : {&Vec3::x, &Vec3::y, &Vec3::z}) {
                if (angle.*axis > joint.high.*axis)
                    moment.*axis -= joint.stop * (angle.*axis - joint.high.*axis);
                if (angle.*axis < joint.low.*axis)
                    moment.*axis -= joint.stop * (angle.*axis - joint.low.*axis);
            }
            const Vec3 torque = parent.q.rotate(moment) - (child.w - parent.w) * joint.damping;
            child.torque += torque;
            parent.torque -= torque;

            if (j == upperNeckJoint) {
                // Upper neck loads, as the load cell at the base of the skull reads them.
                neckAxial += -dot(pull, child.q.rotate({0, 0, 1}));
                neckMoment += -moment.y;
            } else if (j == kneeLeftJoint || j == kneeRightJoint) {
                // Compression of the femur: what the shank and the knee bolster push along the thigh.
                const Vec3 axis = parent.q.rotate({0, 0, -1});
                const std::size_t side = j == kneeLeftJoint ? 0 : 1;
                const double compression = dot(pull - kneeContact[side], axis);
                (side == 0 ? femurL : femurR) += std::max(0.0, compression);
            }
        }
    }

    void applyBelt(const Motion& motion) {
        shoulderTension = 0;
        if (!setup.belted)
            return;
        if (harness) {
            // A harness has neither pretensioner nor load limiter, and spreads its load over two straps.
            shoulderTension = pull(shoulderBelt, motion, shoulderBelt.length, 1e9, nullptr) + pull(*harness, motion, harness->length, 1e9, nullptr);
            pull(lapBelt, motion, lapBelt.length, 1e9, nullptr);
            return;
        }
        const double pretension = fired >= 0 ? 0.07 * smoothstep(0.0, 0.006, time - fired) : 0.0;
        shoulderTension = pull(shoulderBelt, motion, shoulderBelt.length - pretension + payout, 4500, &payout);
        pull(lapBelt, motion, lapBelt.length - 0.4 * pretension, 14000, nullptr);
    }

    void applyContacts(const Motion& motion) {
        using enum BodyPart;
        constexpr double none = 1e30;
        distributedChestLoad = 0;
        kneeContact = {};
        // Seat.
        const auto onCushion = [&](BodyPart part, const Vec3& centre, double radius) {
            const double along = dot(motion.initial(body(part).point(centre)) - hPoint, forward);
            if (along > -0.25 && along < cushionReach)
                planeContact(motion, body(part), centre, radius, cushion, 90e3, none, 2500, 0.6);
        };
        onCushion(pelvis, {}, r(pelvis, 0.125));
        onCushion(thighLeft, {}, r(thighLeft, 0.075));
        onCushion(thighRight, {}, r(thighRight, 0.075));
        planeContact(motion, body(pelvis), {}, r(pelvis, 0.125), seatBack, 60e3, none, 1500, 0.4);
        planeContact(motion, body(lowerTorso), {}, r(lowerTorso, 0.12), seatBack, 60e3, none, 1500, 0.4);
        planeContact(motion, body(upperTorso), {}, r(upperTorso, 0.13), seatBack, 60e3, none, 1500, 0.4);
        planeContact(motion, body(head), {}, r(head, 0.095), seatBack, 40e3, none, 300, 0.3);
        // Floor, toe pan and knee bolster follow the intrusion of the firewall.
        Plane pan = toePan, knees = bolster, dash = dashboard;
        pan.point += forward * toeNow;
        knees.point += forward * (0.6 * toeNow);
        dash.point += forward * (0.5 * toeNow);
        for (const BodyPart foot : {footLeft, footRight})
            for (const Vec3& centre : {at(foot, {-0.09, 0, -0.005}), at(foot, {0.10, 0, -0.005})}) {
                planeContact(motion, body(foot), centre, r(foot, 0.035), floor, 200e3, none, 1200, 1.0);
                planeContact(motion, body(foot), centre, r(foot, 0.035), pan, 200e3, 8000, 1200, 1.0);
            }
        // Behind, the knees and the chest meet the back of a front seat, softer than a dashboard.
        const bool rear = seat.row != 0;
        planeContact(motion, body(thighLeft), at(thighLeft, {0, 0, -0.215}), r(thighLeft, 0.06), knees, rear ? 60e3 : 120e3, rear ? 3000 : 4500, 400, 0.3, &kneeContact[0]);
        planeContact(motion, body(thighRight), at(thighRight, {0, 0, -0.215}), r(thighRight, 0.06), knees, rear ? 60e3 : 120e3, rear ? 3000 : 4500, 400, 0.3, &kneeContact[1]);
        // What stands in front of the chest and of the head.
        if (seat.hasSteeringWheel) {
            const Vec3 hub = wheel + forward * (0.5 * toeNow);
            distributedChestLoad += sphereContact(motion, body(upperTorso), {0.02, 0, 0}, 0.13, hub, 0.10, 150e3, 6000, 300);
            sphereContact(motion, body(head), {}, 0.095, hub, 0.10, 150e3, 6000, 300);
        } else {
            // The dashboard ends at the base of the windscreen: above it there is only glass.
            for (const auto& [part, radius] : {std::pair{upperTorso, r(upperTorso, 0.13)}, std::pair{head, r(head, 0.095)}}) {
                const double height = dot(motion.initial(body(part).x) - seatPoint, upward);
                if (height > 0.20 && height < frontTop)
                    planeContact(motion, body(part), {}, radius, dash, rear ? 60e3 : 100e3, rear ? 3500 : 5000, 300, 0.3);
            }
        }
        bagGauge = 0;
        if (setup.airbag && fired >= 0 && time >= fired)
            applyAirbag(motion);
        // Laminated glass gives under a head, stars, and tears when it has given too much: what comes next goes through.
        for (const auto& [part, radius] : {std::pair{head, r(head, 0.095)}, std::pair{upperTorso, r(upperTorso, 0.13)}, std::pair{lowerTorso, r(lowerTorso, 0.115)}, std::pair{pelvis, r(pelvis, 0.125)}}) {
            const Vec3 centre = body(part).x;
            const Vec3 inCell = motion.initial(centre);
            if (frontWindow.torn <= time && length(inCell - windscreen.normal * dot(inCell - windscreen.point, windscreen.normal) - frontWindow.tornAt) < holeRadius)
                continue;
            if (part != head && !frontWindow.present())
                continue;
            Vec3 load;
            planeContact(motion, body(part), {}, radius, windscreen, 200e3, 5000, 500, 0.3, &load);
            if (!frontWindow.present() || !frontWindow.faces(inCell))
                continue;
            const Vec3 touch = centre - motion.rotation.rotate(windscreen.normal) * radius;
            if (frontWindow.brokenByDummy > time && length(load) > windscreenCrack) {
                frontWindow.brokenByDummy = time;
                strikes.push_back({frontWindow.pane, time, touch, false});
            }
            if (frontWindow.torn > time && radius - dot(inCell - windscreen.point, windscreen.normal) > windscreenStroke) {
                frontWindow.torn = time;
                frontWindow.tornAt = inCell - windscreen.normal * dot(inCell - windscreen.point, windscreen.normal);
                strikes.push_back({frontWindow.pane, time, touch, true});
            }
        }
        planeContact(motion, body(head), {}, r(head, 0.095), roof, 150e3, 6000, 300, 0.3);
        // The door, with what the side structure pushes in; a side airbag stands between it and the occupant.
        Plane trim = door;
        trim.point += left * doorNow;
        const bool cushioned = setup.sideAirbag && sideFired >= 0 && time >= sideFired;
        Plane bag = trim;
        bag.point += trim.normal * (0.09 * (cushioned ? inflation(time - sideFired, 0.012) : 0.0));
        // Above the sill the door is glass: tempered, it holds until something hits it hard enough, then holds nothing.
        const bool broken = sideWindow.present() && (sideWindow.brokenByDummy <= time ||
                                                     (sideWindow.pane < paneBroken.size() && static_cast<double>(paneBroken[sideWindow.pane]) <= time));
        const Plane glass{sideWindow.centre + left * doorNow, sideWindow.outward * -1.0};
        const BodyPart arm = seat.side > 0 ? upperArmLeft : upperArmRight;
        for (const auto& [part, radius] : {std::pair{pelvis, r(pelvis, 0.125)}, std::pair{upperTorso, r(upperTorso, 0.13)}, std::pair{head, r(head, 0.095)},
                                           std::pair{arm, r(arm, 0.05)}}) {
            const bool atWindow = sideWindow.present() && sideWindow.faces(motion.initial(body(part).x) - left * doorNow);
            if (!atWindow) {
                planeContact(motion, body(part), {}, radius, trim, 150e3, none, 500, 0.3);
            } else if (!broken) {
                Vec3 load;
                planeContact(motion, body(part), {}, radius, glass, 250e3, none, 400, 0.3, &load);
                if (length(load) > sideGlassStrength && sideWindow.brokenByDummy > time) {
                    sideWindow.brokenByDummy = time;
                    strikes.push_back({sideWindow.pane, time, body(part).x + motion.rotation.rotate(sideWindow.outward) * radius, false});
                }
            }
            if (cushioned && part != pelvis) {
                planeContact(motion, body(part), {}, radius, bag, 35e3, 2500, 150, 0.2);
                // Across an opening without its glass, the inflated curtain is held by the frame and pulls taut.
                if (atWindow && broken)
                    planeContact(motion, body(part), {}, radius, trim, 60e3, 6000, 300, 0.3);
            }
        }
        applyOutside(motion);
    }

    /// Whether the centre of a body is out of the vehicle: beyond the glass of the side, or beyond that of the windscreen.
    /// A body leaves by the side above the sill of the window; once out, it is out wherever it falls.
    [[nodiscard]] bool isOutside(std::size_t index, const Vec3& inCell) const {
        if (sideWindow.present()) {
            const Vec3 d = inCell - sideWindow.centre - left * doorNow;
            if (dot(d, sideWindow.outward) > 0 && (wasOutside[index] || dot(d, sideWindow.up) > -sideWindow.halfUp))
                return true;
        }
        return frontWindow.torn <= time && dot(inCell - windscreen.point, windscreen.normal) < 0;
    }

    /// The world outside the vehicle: the ground under every body, the obstacle for those that left the vehicle; and how
    /// much of the dummy is out.
    void applyOutside(const Motion& motion) {
        double out = 0, total = 0;
        for (std::size_t i = 0; i < bodyCount; ++i) {
            Body& b = bodies[i];
            const double radius = std::min({sized[i].halfExtent.x, sized[i].halfExtent.y, sized[i].halfExtent.z});
            const auto press = [&](double penetration, const Vec3& normal, double stiffness, double friction) {
                if (penetration <= 0)
                    return;
                const Vec3 at = b.x - normal * radius;
                const Vec3 velocity = b.pointVelocity(at);
                const double closing = -dot(velocity, normal);
                const double force = std::max(0.0, std::min(stiffness * penetration, 12e3 + 0.15 * stiffness * penetration) + 0.05 * std::sqrt(stiffness * b.mass) * closing);
                const Vec3 sliding = velocity + normal * closing;
                b.push(normal * force - sliding * (friction * force / std::max(length(sliding), 0.1)), at);
            };
            press(radius - b.x.z, {0, 0, 1}, 200e3, 0.6);
            const bool away = wasOutside[i] = isOutside(i, motion.initial(b.x));
            total += b.mass;
            if (!away)
                continue;
            out += b.mass;
            if (obstacle) {
                const auto [distance, normal] = obstacle->distance(b.x);
                press(radius - distance, normal, 400e3, 0.3);
            }
        }
        outsideNow = out / total;
    }

    void integrate() {
        const Vec3 gravity{0, 0, -standardGravity};
        for (Body& b : bodies) {
            b.v += (b.force / b.mass + gravity) * step;
            // Euler's equations in the body frame.
            Vec3 w = b.q.inverseRotate(b.w);
            const Vec3 t = b.q.inverseRotate(b.torque) - cross(w, scale(b.inertia, w));
            w += Vec3{t.x / b.inertia.x, t.y / b.inertia.y, t.z / b.inertia.z} * step;
            b.w = b.q.rotate(w);
            b.x += b.v * step;
            const Quat spin = Quat{0, b.w.x, b.w.y, b.w.z} * b.q;
            b.q = Quat{b.q.w + 0.5 * step * spin.w, b.q.x + 0.5 * step * spin.x, b.q.y + 0.5 * step * spin.y, b.q.z + 0.5 * step * spin.z}.unit();
            b.force = {};
            b.torque = {};
        }
    }

    void sample() {
        const double period = channels.period;
        const double count = stepsPerSample;
        const Vec3 gravity{0, 0, -standardGravity};
        const Vec3 headVelocity = body(BodyPart::head).v, chestVelocity = body(BodyPart::upperTorso).v;
        // An accelerometer reads the acceleration less gravity.
        channels.headAcceleration.push_back(length((headVelocity - headVelocityBefore) / period - gravity) / standardGravity);
        channels.chestAcceleration.push_back(length((chestVelocity - chestVelocityBefore) / period - gravity) / standardGravity);
        headVelocityBefore = headVelocity;
        chestVelocityBefore = chestVelocity;
        channels.neckAxialForce.push_back(neckAxial / count);
        channels.neckMoment.push_back(neckMoment / count);
        channels.femurLeft.push_back(femurL / count);
        channels.femurRight.push_back(femurR / count);
        channels.shoulderBeltForce.push_back(beltForce / count);
        // Estimate: the ribs of the dummy give about 7 mm per kilonewton of shoulder belt, less under a spread load.
        channels.chestDeflection.push_back(chestLoad / count);
        channels.airbagPressure.push_back(bagPressure / count);
        channels.ejection.push_back(outside / count);
        neckAxial = neckMoment = femurL = femurR = beltForce = chestLoad = bagPressure = outside = 0;
    }

    void advanceFrame(const Frame& from, const Frame& to) {
        Motion motion{from.cabin, to.cabin, {}, {}};
        toeFrom = toeTo;
        doorFrom = doorTo;
        // Intrusion: how far the firewall came back and the door came in, seen from the passenger cell.
        toeTo = std::min(0.0, dot(meanInCell(to, toeNodes) - toeReference, forward));
        doorTo = -seat.side * std::max(0.0, -seat.side * dot(meanInCell(to, doorNodes) - doorReference, left));
        // The sensors fire the pretensioner and the airbags a few milliseconds after the velocity has changed enough.
        motion.at(1.0);
        const Vec3 changeInCell = motion.rotation.inverseRotate(motion.velocity(hPoint) - startVelocity);
        if (fired < 0 && dot(changeInCell, forward) < -0.7 && std::abs(dot(changeInCell, forward)) > std::abs(dot(changeInCell, left)))
            fired = time + 0.005;
        if (sideFired < 0 && std::abs(dot(changeInCell, left)) > 0.7)
            sideFired = time + 0.004;
        const int steps = stepsPerSample * samplesPerFrame;
        for (int i = 0; i < steps; ++i) {
            const double s = (i + 0.5) / steps;
            motion.at(s);
            toeNow = toeFrom + (toeTo - toeFrom) * s;
            doorNow = doorFrom + (doorTo - doorFrom) * s;
            applyContacts(motion);
            applyBelt(motion);
            applyJoints();
            beltForce += shoulderTension;
            bagPressure += bagGauge;
            outside += outsideNow;
            chestLoad += (harness ? 0.6 : 1.0) * ribsBelt * shoulderTension + ribsSpread * distributedChestLoad;
            integrate();
            time += step;
            if ((i + 1) % stepsPerSample == 0)
                sample();
        }
        motion.at(1.0);
        frames.push_back(snapshot(motion));
    }
};

Occupant::Occupant(const Scene& scene, std::size_t seat, const OccupantSetup& setup) : state(std::make_unique<State>()) {
    state->setup = setup;
    state->seat = scene.vehicle.seats.at(seat);
    // The driver is an adult, and only the front seats have a frontal airbag.
    if (seat == 0)
        state->setup.dummy = DummyKind::adult;
    if (state->seat.row != 0)
        state->setup.airbag = false;
    state->setup.dummy = static_cast<DummyKind>(std::clamp(static_cast<int>(state->setup.dummy), 0, dummyKindCount - 1));
    state->pose(scene, seat);
    Motion motion{{}, {}, {}, Quat{1, 0, 0, 0}};
    motion.from = motion.to = {Vec3{}, Quat{1, 0, 0, 0}};
    state->frames.push_back(state->snapshot(motion));
    state->channels.headAcceleration.push_back(1.0);
    state->channels.chestAcceleration.push_back(1.0);
    for (auto* channel : {&state->channels.neckAxialForce, &state->channels.neckMoment, &state->channels.femurLeft, &state->channels.femurRight,
                          &state->channels.shoulderBeltForce, &state->channels.chestDeflection, &state->channels.airbagPressure, &state->channels.ejection})
        channel->push_back(0.0);
}

Occupant::~Occupant() = default;
Occupant::Occupant(Occupant&&) noexcept = default;
Occupant& Occupant::operator=(Occupant&&) noexcept = default;

void Occupant::follow(std::span<const Frame> frames, std::span<const float> paneBroken) {
    state->paneBroken = paneBroken;
    while (state->followed + 1 < frames.size()) {
        state->advanceFrame(frames[state->followed], frames[state->followed + 1]);
        ++state->followed;
    }
}

const std::vector<OccupantFrame>& Occupant::frames() const { return state->frames; }
const InjuryChannels& Occupant::channels() const { return state->channels; }
const OccupantSetup& Occupant::setup() const { return state->setup; }
DummyLimits Occupant::limits() const { return injuryLimits(state->dummy); }
const std::vector<GlassStrike>& Occupant::strikes() const { return state->strikes; }
double Occupant::fireTime() const { return state->fired; }

Injuries Occupant::injuries() const {
    const InjuryChannels& c = state->channels;
    Injuries result;
    if (c.size() < 8)
        return result;
    const std::vector<double> headG = filterChannel(c.headAcceleration, c.period, ChannelClass::cfc1000);
    const std::vector<double> chestG = filterChannel(c.chestAcceleration, c.period, ChannelClass::cfc180);
    const std::vector<double> axial = filterChannel(c.neckAxialForce, c.period, ChannelClass::cfc600);
    const std::vector<double> moment = filterChannel(c.neckMoment, c.period, ChannelClass::cfc600);
    const std::vector<double> left = filterChannel(c.femurLeft, c.period, ChannelClass::cfc600);
    const std::vector<double> right = filterChannel(c.femurRight, c.period, ChannelClass::cfc600);
    const HeadInjury hic = headInjuryCriterion(headG, c.period);
    result.hic15 = hic.value;
    result.hicStart = hic.start;
    result.hicEnd = hic.end;
    result.headPeak = std::ranges::max(headG);
    result.chestClip = sustainedLevel(chestG, c.period);
    result.chestDeflection = std::ranges::max(c.chestDeflection);
    result.femurLeft = std::ranges::max(left);
    result.femurRight = std::ranges::max(right);
    result.shoulderBeltPeak = std::ranges::max(c.shoulderBeltForce);
    result.airbagPeak = std::ranges::max(c.airbagPressure);
    result.ejection = std::ranges::max(c.ejection);
    result.ejectionEnd = c.ejection.back();
    result.neckTension = std::ranges::max(axial);
    // Nij: axial force and bending moment against the intercepts of the dummy.
    const DummyLimits limit = injuryLimits(state->dummy);
    for (std::size_t i = 0; i < axial.size(); ++i) {
        const double force = axial[i] > 0 ? axial[i] / limit.neckTension : -axial[i] / limit.neckCompression;
        const double bending = moment[i] > 0 ? moment[i] / limit.neckFlexion : -moment[i] / limit.neckExtension;
        result.neckInjury = std::max(result.neckInjury, force + bending);
    }
    // The risk curves are those of the adult: the criteria of a child are brought to its scale by the ratio of the limits.
    const DummyLimits adult = injuryLimits(DummyKind::adult);
    result.headRisk = headInjuryRisk(result.hic15 * adult.hic15 / limit.hic15);
    result.chestRisk = chestInjuryRisk(result.chestDeflection * adult.chestDeflection / limit.chestDeflection);
    result.neckRisk = neckInjuryRisk(result.neckInjury);
    result.femurRisk = limit.femur > 0 ? femurInjuryRisk(std::max(result.femurLeft, result.femurRight)) : 0.0;
    result.combinedRisk = 1 - (1 - result.headRisk) * (1 - result.chestRisk) * (1 - result.neckRisk) * (1 - result.femurRisk);
    return result;
}

}  // namespace impactsim
