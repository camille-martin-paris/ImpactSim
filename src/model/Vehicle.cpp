// SPDX-License-Identifier: Apache-2.0
// A vehicle generated from its dimensions: a body shell lofted through cross-sections, the front structure that absorbs a
// frontal impact (bumper beam, rails, firewall), a powertrain block, wheels, and the welds that hold them together.
// Along the vehicle, `s` is the distance from the nose: x = -s.
module impactsim.model;

import std;
import impactsim.core;

namespace impactsim {

VehicleSpec vehicleSpec(VehicleKind kind) {
    VehicleSpec spec;
    spec.kind = kind;
    switch (kind) {
    case VehicleKind::cityCar:
        spec.name = "city car";
        spec.length = 3.75; spec.width = 1.68; spec.height = 1.48;
        spec.wheelbase = 2.42; spec.frontOverhang = 0.74; spec.track = 1.46;
        spec.hoodHeight = 0.98; spec.noseHeight = 0.76; spec.hoodLength = 0.86; spec.windscreenRun = 0.72;
        spec.roofEnd = 3.15; spec.rearGlassRun = 0.42; spec.deckHeight = 1.02;
        spec.wheelRadius = 0.29; spec.wheelWidth = 0.18;
        spec.mass = 1050; spec.powertrainMass = 140;
        spec.colour = {0.05f, 0.33f, 0.62f};
        break;
    case VehicleKind::sedan:
        spec.name = "sedan";
        break;
    case VehicleKind::suv:
        spec.name = "SUV";
        spec.length = 4.65; spec.width = 1.88; spec.height = 1.68;
        spec.wheelbase = 2.72; spec.frontOverhang = 0.92; spec.track = 1.62; spec.groundClearance = 0.21;
        spec.hoodHeight = 1.12; spec.noseHeight = 0.92; spec.hoodLength = 1.12; spec.windscreenRun = 0.66;
        spec.roofEnd = 4.05; spec.rearGlassRun = 0.42; spec.deckHeight = 1.12;
        spec.wheelRadius = 0.36; spec.wheelWidth = 0.24;
        spec.mass = 1850; spec.powertrainMass = 240;
        spec.colour = {0.72f, 0.74f, 0.76f};
        break;
    case VehicleKind::van:
        spec.name = "van";
        spec.length = 4.95; spec.width = 1.95; spec.height = 1.95;
        spec.wheelbase = 3.0; spec.frontOverhang = 0.95; spec.track = 1.66; spec.groundClearance = 0.19;
        spec.hoodHeight = 1.16; spec.noseHeight = 0.96; spec.hoodLength = 0.72; spec.windscreenRun = 0.62;
        spec.roofEnd = 4.78; spec.rearGlassRun = 0.12; spec.deckHeight = 1.25; spec.tumblehome = 0.08;
        spec.wheelRadius = 0.34; spec.wheelWidth = 0.22;
        spec.mass = 2050; spec.powertrainMass = 230;
        spec.colour = {0.93f, 0.93f, 0.90f};
        break;
    }
    return spec;
}

namespace {

/// Piecewise-linear interpolation through (s, value) pairs sorted by s.
double interpolate(std::span<const std::pair<double, double>> points, double s) {
    if (s <= points.front().first)
        return points.front().second;
    for (std::size_t i = 1; i < points.size(); ++i)
        if (s <= points[i].first) {
            const double t = (s - points[i - 1].first) / std::max(1e-9, points[i].first - points[i - 1].first);
            return points[i - 1].second + t * (points[i].second - points[i - 1].second);
        }
    return points.back().second;
}

struct Point2 {
    double y = 0, z = 0;
};

/// `count + 1` points at equal arc lengths along a polyline.
std::vector<Point2> resample(std::span<const Point2> polyline, std::size_t count) {
    std::vector<double> along(polyline.size(), 0.0);
    for (std::size_t i = 1; i < polyline.size(); ++i)
        along[i] = along[i - 1] + std::hypot(polyline[i].y - polyline[i - 1].y, polyline[i].z - polyline[i - 1].z);
    std::vector<Point2> result;
    result.reserve(count + 1);
    std::size_t segment = 1;
    for (std::size_t k = 0; k <= count; ++k) {
        const double target = along.back() * static_cast<double>(k) / static_cast<double>(count);
        while (segment + 1 < polyline.size() && along[segment] < target)
            ++segment;
        const double span = std::max(1e-12, along[segment] - along[segment - 1]);
        const double t = std::clamp((target - along[segment - 1]) / span, 0.0, 1.0);
        result.push_back({polyline[segment - 1].y + t * (polyline[segment].y - polyline[segment - 1].y),
                          polyline[segment - 1].z + t * (polyline[segment].z - polyline[segment - 1].z)});
    }
    return result;
}

class Builder {
public:
    explicit Builder(const VehicleSpec& specification) : spec(specification), h(spec.meshSize), minimumHeight(0.16 * spec.meshSize) {
        vehicle.spec = spec;
        mesh().materials = {materials::mildSteel(), materials::highStrengthSteel(), materials::boronSteel(), materials::aluminium(),
                            materials::laminatedGlass(), materials::polymer(), materials::rubber(), materials::temperedGlass()};
        sCowl = spec.hoodLength;
        sRoofStart = spec.hoodLength + spec.windscreenRun;
        sRoofEnd = spec.roofEnd;
        sDeck = std::min(spec.length - 0.05, spec.roofEnd + spec.rearGlassRun);
        beltLine = spec.hoodHeight + 0.03;
        sFrontAxle = spec.frontOverhang;
        sRearAxle = spec.frontOverhang + spec.wheelbase;
        sBPillar = sCowl + 1.42;
        vehicle.cowlX = -sCowl;
    }

    Vehicle build() {
        buildShell();
        buildPanes();
        buildFrontStructure();
        buildPowertrain();
        buildWheels();
        distributeMass();
        buildSeats();
        return std::move(vehicle);
    }

private:
    enum Material : std::uint32_t { mild, highStrength, boron, aluminium, laminated, polymer, rubber, tempered };

    Mesh& mesh() { return vehicle.mesh; }

    // ---------------------------------------------------------------------------------------------------- body outline

    double top(double s) const {
        const std::array<std::pair<double, double>, 7> points{{{0.0, spec.noseHeight},
                                                               {sCowl, spec.hoodHeight},
                                                               {sRoofStart, spec.height},
                                                               {sRoofEnd, spec.height - 0.02},
                                                               {sDeck, spec.deckHeight},
                                                               {spec.length - 0.02, spec.deckHeight - 0.05},
                                                               {spec.length, spec.deckHeight - 0.08}}};
        // A short average rounds the corners of the outline.
        const double d = 0.07;
        return (interpolate(points, s - d) + 2 * interpolate(points, s) + interpolate(points, s + d)) / 4;
    }
    double bottom(double s) const {
        const double front = std::clamp(1 - s / 0.55, 0.0, 1.0);
        const double rear = std::clamp(1 - (spec.length - s) / 0.6, 0.0, 1.0);
        return spec.groundClearance + 0.11 * front * front + 0.15 * rear * rear;
    }
    double halfWidth(double s) const {
        const double front = std::clamp(1 - s / 0.9, 0.0, 1.0);
        const double rear = std::clamp(1 - (spec.length - s) / 0.8, 0.0, 1.0);
        return spec.width / 2 * (1 - 0.17 * std::pow(front, 2.5) - 0.11 * std::pow(rear, 2.5));
    }
    double belt(double s) const { return std::min(beltLine, top(s)); }
    bool hasGreenhouse(double s) const { return top(s) - beltLine > 0.09; }

    /// The right half of the cross-section at `s`, from the bottom centre round to the top centre.
    std::vector<Point2> section(double s) const {
        const double w = halfWidth(s), zb = bottom(s), zt = top(s), zl = belt(s);
        const double sill = 0.10;
        std::vector<Point2> p{{0, zb}, {w - sill, zb}, {w - 0.02, zb + 0.04}, {w, zb + sill}, {w + 0.015, (zb + sill + zl) / 2}};
        if (hasGreenhouse(s)) {
            const double lean = spec.tumblehome * (zt - zl);
            const double corner = 0.07;
            p.push_back({w, zl});
            p.push_back({w - lean + 0.01, zt - corner});
            p.push_back({w - lean - corner, zt - 0.008});
            p.push_back({(w - lean) * 0.5, zt + 0.018});
            p.push_back({0, zt + 0.025});
        } else {
            const double corner = 0.07;
            p.push_back({w, zt - corner});
            p.push_back({w - corner, zt - 0.005});
            p.push_back({w * 0.5, zt + 0.02});
            p.push_back({0, zt + 0.028});
        }
        return p;
    }

    std::uint32_t part(std::string_view partName, PartKind kind, Surface surface, Material material, double thickness,
                       std::array<float, 3> colour) {
        for (std::uint32_t i = 0; i < mesh().parts.size(); ++i)
            if (mesh().parts[i].name == partName)
                return i;
        mesh().parts.push_back({std::string(partName), kind, surface, material, thickness, colour});
        return static_cast<std::uint32_t>(mesh().parts.size() - 1);
    }

    /// Adds the triangle with the winding whose normal points away from `inside`. A sliver is dropped: it would add nothing
    /// to the surface and would force a tiny time step on an explicit solver.
    void triangle(std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t partIndex, const Vec3& inside) {
        const Vec3& pa = mesh().nodes[a];
        const Vec3& pb = mesh().nodes[b];
        const Vec3& pc = mesh().nodes[c];
        const Vec3 normal = cross(pb - pa, pc - pa);
        const double longest = std::sqrt(std::max({lengthSquared(pb - pa), lengthSquared(pc - pb), lengthSquared(pa - pc)}));
        if (longest < 1e-9 || length(normal) / longest < minimumHeight)
            return;
        const Vec3 centroid = (pa + pb + pc) / 3.0;
        if (dot(normal, centroid - inside) < 0)
            std::swap(b, c);
        mesh().triangles.push_back({{a, b, c}, partIndex});
    }

    /// Removes the nodes that no triangle uses, and renumbers.
    void dropUnusedNodes() {
        std::vector<std::uint8_t> used(mesh().nodes.size(), 0);
        for (const Triangle& t : mesh().triangles)
            for (const std::uint32_t node : t.nodes)
                used[node] = 1;
        std::vector<std::uint32_t> renumber(mesh().nodes.size(), 0);
        std::uint32_t next = 0;
        for (std::size_t i = 0; i < used.size(); ++i)
            if (used[i]) {
                mesh().nodes[next] = mesh().nodes[i];
                mesh().flags[next] = mesh().flags[i];
                mesh().addedMass[next] = mesh().addedMass[i];
                renumber[i] = next++;
            }
        mesh().nodes.resize(next);
        mesh().flags.resize(next);
        mesh().addedMass.resize(next);
        for (Triangle& t : mesh().triangles)
            for (std::uint32_t& node : t.nodes)
                node = renumber[node];
        shellNodes.resize(next);
        std::iota(shellNodes.begin(), shellNodes.end(), 0u);
    }

    /// Bars from each node of `from` to its `count` nearest nodes among `to` closer than `reach`.
    void weld(std::span<const std::uint32_t> from, std::span<const std::uint32_t> to, std::size_t count, double reach, double area,
              Material material) {
        std::vector<std::pair<double, std::uint32_t>> nearest;
        for (const std::uint32_t a : from) {
            nearest.clear();
            for (const std::uint32_t b : to)
                if (b != a) {
                    const double d = lengthSquared(mesh().nodes[b] - mesh().nodes[a]);
                    if (d < reach * reach && d > 1e-10)
                        nearest.emplace_back(d, b);
                }
            const std::size_t kept = std::min(count, nearest.size());
            std::partial_sort(nearest.begin(), nearest.begin() + static_cast<std::ptrdiff_t>(kept), nearest.end());
            for (std::size_t i = 0; i < kept; ++i)
                mesh().links.push_back({a, nearest[i].second, area, material});
        }
    }

    // ------------------------------------------------------------------------------------------------------- body shell

    std::uint32_t classify(const Vec3& centroid, const Vec3& normal) {
        const double s = -centroid.x;
        const auto paint = spec.colour;
        const std::array<float, 3> dark{0.06f, 0.06f, 0.07f};
        const bool side = std::abs(normal.y) > 0.5;
        if (normal.z < -0.6)
            return part("underbody", PartKind::underbody, Surface::metal, highStrength, 0.0015, {0.16f, 0.17f, 0.18f});
        const bool frontEnd = s < 0.20, rearEnd = s > spec.length - 0.20;
        if ((frontEnd || rearEnd) && normal.z < 0.7) {
            const double w = halfWidth(s);
            if (std::abs(centroid.y) > 0.48 * w && centroid.z > (frontEnd ? spec.noseHeight - 0.22 : spec.deckHeight - 0.30) &&
                centroid.z < (frontEnd ? spec.noseHeight - 0.02 : spec.deckHeight - 0.08))
                return frontEnd ? part("headlamps", PartKind::light, Surface::light, polymer, 0.003, {1.0f, 0.97f, 0.88f})
                                : part("tail lamps", PartKind::light, Surface::light, polymer, 0.003, {0.85f, 0.04f, 0.04f});
            if (frontEnd && std::abs(centroid.y) < 0.42 * w && centroid.z < spec.noseHeight - 0.18 && centroid.z > bottom(s) + 0.10)
                return part("grille", PartKind::fascia, Surface::plastic, polymer, 0.003, dark);
            return part(frontEnd ? "front bumper" : "rear bumper", PartKind::fascia, Surface::paint, polymer, 0.003, paint);
        }
        if (hasGreenhouse(s) && centroid.z > beltLine + 0.02) {
            const std::array<float, 3> tint{0.30f, 0.42f, 0.46f};
            if (s < sRoofStart - 0.03)
                return side ? part("A pillars", PartKind::structure, Surface::paint, boron, 0.0016, paint)
                            : part("windscreen", PartKind::glass, Surface::glass, laminated, 0.0045, tint);
            if (s > sRoofEnd + 0.03)
                return side ? part("C pillars", PartKind::structure, Surface::paint, boron, 0.0016, paint)
                            : part("rear window", PartKind::glass, Surface::glass, tempered, 0.004, tint);
            if (normal.z > 0.72)
                return part("roof", PartKind::panel, Surface::paint, mild, 0.0008, paint);
            if (std::abs(s - sBPillar) < 0.065 || centroid.z > top(s) - 0.10 || s < sRoofStart + 0.10 || s > sRoofEnd - 0.10)
                return part("B pillars and roof rails", PartKind::structure, Surface::paint, boron, 0.0016, paint);
            return part("side windows", PartKind::glass, Surface::glass, tempered, 0.004, tint);
        }
        if (normal.z > 0.7) {
            if (s < sCowl + 0.03)
                return part("bonnet", PartKind::panel, Surface::paint, mild, 0.0008, paint);
            return part("boot lid", PartKind::panel, Surface::paint, mild, 0.0008, paint);
        }
        const double doorStart = sFrontAxle + spec.wheelRadius + 0.20;
        const double doorEnd = sRearAxle - spec.wheelRadius - 0.12;
        if (s > doorStart && s < doorEnd && centroid.z < bottom(s) + 0.17)
            return part("sills", PartKind::structure, Surface::paint, boron, 0.0016, paint);
        if (s <= doorStart)
            return part("front wings", PartKind::panel, Surface::paint, mild, 0.0008, paint);
        if (s < sBPillar)
            return part("front doors", PartKind::panel, Surface::paint, mild, 0.0009, paint);
        if (s < doorEnd)
            return part("rear doors", PartKind::panel, Surface::paint, mild, 0.0009, paint);
        return part("rear quarters", PartKind::panel, Surface::paint, mild, 0.0008, paint);
    }

    void buildShell() {
        const std::size_t stations = std::max<std::size_t>(8, static_cast<std::size_t>(std::lround(spec.length / h)));
        double perimeter = 0;
        for (double s = 0; s <= spec.length; s += 0.25) {
            const auto p = section(s);
            double sum = 0;
            for (std::size_t i = 1; i < p.size(); ++i)
                sum += std::hypot(p[i].y - p[i - 1].y, p[i].z - p[i - 1].z);
            perimeter = std::max(perimeter, sum);
        }
        const std::size_t half = std::clamp<std::size_t>(static_cast<std::size_t>(std::lround(perimeter / h)), 10, 80);
        const std::size_t ring = 2 * half;

        // Nodes of the rings. A node near the edge of a wheel arch is moved onto it, so that the cut is a clean arc.
        std::vector<std::vector<std::uint32_t>> rings(stations + 1, std::vector<std::uint32_t>(ring));
        const double arch = spec.wheelRadius + 0.055;
        for (std::size_t i = 0; i <= stations; ++i) {
            double s = spec.length * static_cast<double>(i) / static_cast<double>(stations);
            const auto points = resample(section(s), half);
            for (std::size_t k = 0; k < ring; ++k) {
                const std::size_t j = k <= half ? k : ring - k;
                const double sign = k <= half ? 1.0 : -1.0;
                Vec3 p{-s, sign * points[j].y, points[j].z};
                if (std::abs(p.y) > halfWidth(s) - 0.13 && p.z < spec.wheelRadius + arch + 0.05)
                    for (const double axle : {sFrontAxle, sRearAxle}) {
                        const double dx = -p.x - axle, dz = p.z - spec.wheelRadius;
                        const double d = std::hypot(dx, dz);
                        if (std::abs(d - arch) < 0.55 * h && d > 1e-6) {
                            p.x = -(axle + dx * arch / d);
                            p.z = spec.wheelRadius + dz * arch / d;
                        }
                    }
                std::uint8_t nodeFlags = 0;
                if (s > sCowl + 0.55 && s < sRoofEnd && p.z < beltLine)
                    nodeFlags |= nodeCabin;
                rings[i][k] = mesh().addNode(p, nodeFlags);
            }
        }
        const auto inWheelOpening = [&](const Vec3& centroid, const Vec3& normal) {
            for (const double axle : {sFrontAxle, sRearAxle}) {
                const double dx = -centroid.x - axle;
                if (std::abs(normal.y) > 0.5 && std::hypot(dx, centroid.z - spec.wheelRadius) < arch - 0.01)
                    return true;
                // The floor is open above the tyre.
                if (normal.z < -0.6 && std::abs(dx) < spec.wheelRadius + 0.04 && std::abs(centroid.y) > spec.track / 2 - spec.wheelWidth / 2 - 0.05)
                    return true;
            }
            return false;
        };
        const auto quad = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d, const Vec3& inside, std::optional<std::uint32_t> forced) {
            const Vec3 centroid = (mesh().nodes[a] + mesh().nodes[b] + mesh().nodes[c] + mesh().nodes[d]) / 4.0;
            Vec3 normal = normalized(cross(mesh().nodes[c] - mesh().nodes[a], mesh().nodes[d] - mesh().nodes[b]), Vec3{0, 0, 1});
            if (dot(normal, centroid - inside) < 0)
                normal = -normal;
            if (!forced && inWheelOpening(centroid, normal))
                return;
            const std::uint32_t partIndex = forced ? *forced : classify(centroid, normal);
            // The shorter diagonal makes the better pair of triangles.
            if (lengthSquared(mesh().nodes[c] - mesh().nodes[a]) <= lengthSquared(mesh().nodes[d] - mesh().nodes[b])) {
                triangle(a, b, c, partIndex, inside);
                triangle(a, c, d, partIndex, inside);
            } else {
                triangle(a, b, d, partIndex, inside);
                triangle(b, c, d, partIndex, inside);
            }
        };
        for (std::size_t i = 0; i < stations; ++i) {
            const double s = spec.length * (static_cast<double>(i) + 0.5) / static_cast<double>(stations);
            const Vec3 inside{-s, 0, (bottom(s) + top(s)) / 2};
            for (std::size_t k = 0; k < ring; ++k)
                quad(rings[i][k], rings[i][(k + 1) % ring], rings[i + 1][(k + 1) % ring], rings[i + 1][k], inside, std::nullopt);
        }

        // The ends are closed by rings that shrink towards a centre node and bulge outwards. Each ring has fewer nodes than
        // the one around it, so that the triangles keep their proportions.
        const auto cap = [&](const std::vector<std::uint32_t>& outer, double s, double direction) {
            const std::size_t layers = std::max<std::size_t>(2, static_cast<std::size_t>(std::lround(0.45 / h)));
            const Vec3 centre{-s, 0, (bottom(s) + top(s)) / 2};
            const Vec3 inside = centre - Vec3{direction * 0.5, 0, 0};
            const Vec3 normal{direction, 0, 0};
            const auto stitch = [&](const std::vector<std::uint32_t>& a, const std::vector<std::uint32_t>& b) {
                const std::size_t n = a.size(), m = b.size();
                for (std::size_t i = 0, j = 0; i < n || j < m;) {
                    const bool advanceOuter = j >= m || (i < n && (static_cast<double>(i) + 0.5) / static_cast<double>(n) <= (static_cast<double>(j) + 0.5) / static_cast<double>(m));
                    const Vec3 c = (mesh().nodes[a[i % n]] + mesh().nodes[b[j % m]]) / 2.0;
                    if (advanceOuter) {
                        triangle(a[i % n], a[(i + 1) % n], b[j % m], classify(c, normal), inside);
                        ++i;
                    } else {
                        triangle(a[i % n], b[(j + 1) % m], b[j % m], classify(c, normal), inside);
                        ++j;
                    }
                }
            };
            std::vector<std::uint32_t> previous = outer;
            for (std::size_t layer = 1; layer <= layers; ++layer) {
                const double f = 1.0 - static_cast<double>(layer) / static_cast<double>(layers + 1);
                const std::size_t count = std::max<std::size_t>(6, static_cast<std::size_t>(std::lround(static_cast<double>(ring) * f)));
                std::vector<std::uint32_t> current(count);
                for (std::size_t k = 0; k < count; ++k) {
                    // A point of the outer ring at the same fraction of its turn, brought towards the centre.
                    const double at = static_cast<double>(k) * static_cast<double>(ring) / static_cast<double>(count);
                    const std::size_t k0 = static_cast<std::size_t>(at) % ring;
                    const Vec3 onRing = lerp(mesh().nodes[outer[k0]], mesh().nodes[outer[(k0 + 1) % ring]], at - std::floor(at));
                    Vec3 p = centre + (onRing - centre) * f;
                    p.x = centre.x + direction * 0.07 * (1 - f * f);
                    current[k] = mesh().addNode(p);
                }
                stitch(previous, current);
                previous = std::move(current);
            }
            const std::uint32_t middle = mesh().addNode(centre + Vec3{direction * 0.07, 0, 0});
            for (std::size_t k = 0; k < previous.size(); ++k)
                triangle(previous[k], previous[(k + 1) % previous.size()], middle, classify(mesh().nodes[middle], normal), inside);
        };
        cap(rings.front(), 0.0, 1.0);
        cap(rings.back(), spec.length, -1.0);
        dropUnusedNodes();
    }

    // -------------------------------------------------------------------------------------------------- front structure

    /// A closed tube of rectangular section along `axis` from `start`, braced by a diagonal in each ring.
    std::vector<std::uint32_t> tube(const Vec3& start, const Vec3& axis, double tubeLength, const Vec3& u, const Vec3& v,
                                    const std::function<std::uint32_t(double)>& partAt) {
        const std::size_t segments = std::max<std::size_t>(2, static_cast<std::size_t>(std::lround(tubeLength / h)));
        std::vector<std::uint32_t> created;
        std::array<std::uint32_t, 4> previous{};
        for (std::size_t i = 0; i <= segments; ++i) {
            const double t = tubeLength * static_cast<double>(i) / static_cast<double>(segments);
            const Vec3 centre = start + axis * t;
            const std::array<std::uint32_t, 4> current{mesh().addNode(centre - u - v, nodeInternal), mesh().addNode(centre + u - v, nodeInternal),
                                                       mesh().addNode(centre + u + v, nodeInternal), mesh().addNode(centre - u + v, nodeInternal)};
            created.insert(created.end(), current.begin(), current.end());
            mesh().links.push_back({current[0], current[2], 0.6e-4, highStrength});
            mesh().links.push_back({current[1], current[3], 0.6e-4, highStrength});
            if (i > 0) {
                const Vec3 inside = start + axis * (t - 0.5 * tubeLength / static_cast<double>(segments));
                const std::uint32_t partIndex = partAt(t);
                for (std::size_t k = 0; k < 4; ++k) {
                    triangle(previous[k], previous[(k + 1) % 4], current[(k + 1) % 4], partIndex, inside);
                    triangle(previous[k], current[(k + 1) % 4], current[k], partIndex, inside);
                }
            }
            previous = current;
        }
        return created;
    }

    void buildFrontStructure() {
        const std::array<float, 3> steel{0.55f, 0.57f, 0.60f};
        const double railY = std::min(spec.track / 2 - spec.wheelWidth / 2 - 0.16, 0.30 * spec.width);
        const double railZ = spec.groundClearance + 0.30;
        const std::uint32_t crashBox = part("crash boxes", PartKind::structure, Surface::metal, mild, 0.0016, {0.80f, 0.55f, 0.12f});
        const std::uint32_t rail = part("front rails", PartKind::structure, Surface::metal, highStrength, 0.0019, steel);
        const std::uint32_t beam = part("bumper beam", PartKind::structure, Surface::metal, boron, 0.0020, {0.35f, 0.38f, 0.42f});

        const double beamS = 0.13;
        const double beamHalf = halfWidth(beamS) - 0.10;
        const auto beamNodes = tube({-beamS, -beamHalf, railZ}, {0, 1, 0}, 2 * beamHalf, {0.035, 0, 0}, {0, 0, 0.055}, [&](double) { return beam; });

        const double railStart = beamS + 0.04;
        const double railLength = sCowl + 0.45 - railStart;
        std::vector<std::uint32_t> railNodes;
        for (const double side : {1.0, -1.0}) {
            const auto nodes = tube({-railStart, side * railY, railZ}, {-1, 0, 0}, railLength, {0, 0.04, 0}, {0, 0, 0.055},
                                    [&](double t) { return t < 0.24 ? crashBox : rail; });
            // The front ring of a rail is welded to the bumper beam.
            weld(std::span(nodes).first(4), beamNodes, 2, 0.20, 2.0e-4, highStrength);
            railNodes.insert(railNodes.end(), nodes.begin(), nodes.end());
        }
        // Behind the firewall the rails run under the floor, welded to it; ahead, a few welds tie them to the wings.
        std::vector<std::uint32_t> rear, front;
        for (const std::uint32_t node : railNodes)
            (-mesh().nodes[node].x > sCowl - 0.12 ? rear : front).push_back(node);
        weld(rear, shellNodes, 2, 0.45, 1.5e-4, highStrength);
        std::vector<std::uint32_t> sparse;
        for (std::size_t i = 0; i < front.size(); i += 6)
            sparse.push_back(front[i]);
        weld(sparse, shellNodes, 1, 0.60, 0.4e-4, mild);
        weld(beamNodes, shellNodes, 1, 0.30, 0.3e-4, polymer);
        structureNodes = railNodes;

        // Firewall: a panel across the body ahead of the occupants' feet, welded to the shell all round.
        const std::uint32_t firewall = part("firewall", PartKind::structure, Surface::metal, highStrength, 0.0012, {0.42f, 0.44f, 0.47f});
        const double s = sCowl - 0.08;
        const double w = halfWidth(s) - 0.04, z0 = bottom(s) + 0.02, z1 = top(s) - 0.06;
        const std::size_t ny = std::max<std::size_t>(4, static_cast<std::size_t>(std::lround(2 * w / h)));
        const std::size_t nz = std::max<std::size_t>(3, static_cast<std::size_t>(std::lround((z1 - z0) / h)));
        std::vector<std::uint32_t> grid((ny + 1) * (nz + 1)), boundary;
        for (std::size_t j = 0; j <= nz; ++j)
            for (std::size_t i = 0; i <= ny; ++i) {
                const std::uint32_t node = mesh().addNode({-s, -w + 2 * w * static_cast<double>(i) / static_cast<double>(ny),
                                                           z0 + (z1 - z0) * static_cast<double>(j) / static_cast<double>(nz)}, nodeInternal);
                grid[j * (ny + 1) + i] = node;
                if (i == 0 || j == 0 || i == ny || j == nz)
                    boundary.push_back(node);
            }
        const Vec3 behind{-s - 1.0, 0, (z0 + z1) / 2};
        for (std::size_t j = 0; j < nz; ++j)
            for (std::size_t i = 0; i < ny; ++i) {
                const std::uint32_t a = grid[j * (ny + 1) + i], b = grid[j * (ny + 1) + i + 1];
                const std::uint32_t c = grid[(j + 1) * (ny + 1) + i + 1], d = grid[(j + 1) * (ny + 1) + i];
                triangle(a, b, c, firewall, behind);
                triangle(a, c, d, firewall, behind);
            }
        weld(boundary, shellNodes, 2, 0.30, 1.0e-4, highStrength);
        weld(grid, railNodes, 1, 0.14, 1.5e-4, highStrength);
        structureNodes.insert(structureNodes.end(), grid.begin(), grid.end());
        firewallNodes = grid;
    }

    // ------------------------------------------------------------------------------------------------------- powertrain

    void buildPowertrain() {
        const std::uint32_t block = part("powertrain", PartKind::powertrain, Surface::metal, aluminium, 0.012, {0.30f, 0.31f, 0.33f});
        const double sCentre = std::min(sFrontAxle, sCowl - 0.42);
        const Vec3 half{0.27, std::min(0.34, 0.2 * spec.width), 0.22};
        const double zCentre = spec.groundClearance + 0.14 + half.z;
        const Vec3 centre{-sCentre, 0, std::min(zCentre, top(sCentre) - half.z - 0.08)};
        const std::array<std::size_t, 3> n{4, 5, 3};
        std::map<std::array<std::size_t, 3>, std::uint32_t> index;
        const auto at = [&](std::size_t i, std::size_t j, std::size_t k) {
            const std::array<std::size_t, 3> key{i, j, k};
            if (const auto it = index.find(key); it != index.end())
                return it->second;
            const Vec3 p{centre.x - half.x + 2 * half.x * static_cast<double>(i) / static_cast<double>(n[0]),
                         centre.y - half.y + 2 * half.y * static_cast<double>(j) / static_cast<double>(n[1]),
                         centre.z - half.z + 2 * half.z * static_cast<double>(k) / static_cast<double>(n[2])};
            const std::uint32_t node = mesh().addNode(p, nodeInternal);
            engineNodes.push_back(node);
            return index.emplace(key, node).first->second;
        };
        const auto face = [&](std::size_t fixed, std::size_t value) {
            const std::size_t u = (fixed + 1) % 3, v = (fixed + 2) % 3;
            for (std::size_t a = 0; a < n[u]; ++a)
                for (std::size_t b = 0; b < n[v]; ++b) {
                    std::array<std::array<std::size_t, 3>, 4> corner{};
                    const std::array<std::pair<std::size_t, std::size_t>, 4> offsets{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}};
                    for (std::size_t c = 0; c < 4; ++c) {
                        corner[c][fixed] = value;
                        corner[c][u] = a + offsets[c].first;
                        corner[c][v] = b + offsets[c].second;
                    }
                    const std::uint32_t p0 = at(corner[0][0], corner[0][1], corner[0][2]), p1 = at(corner[1][0], corner[1][1], corner[1][2]);
                    const std::uint32_t p2 = at(corner[2][0], corner[2][1], corner[2][2]), p3 = at(corner[3][0], corner[3][1], corner[3][2]);
                    triangle(p0, p1, p2, block, centre);
                    triangle(p0, p2, p3, block, centre);
                }
        };
        for (std::size_t axis = 0; axis < 3; ++axis) {
            face(axis, 0);
            face(axis, n[axis]);
        }
        // Internal bracing keeps the block from collapsing: it is far stiffer than the sheet metal around it.
        const std::uint32_t corners[8] = {at(0, 0, 0), at(n[0], 0, 0), at(0, n[1], 0), at(n[0], n[1], 0),
                                          at(0, 0, n[2]), at(n[0], 0, n[2]), at(0, n[1], n[2]), at(n[0], n[1], n[2])};
        for (std::size_t a = 0; a < 8; ++a)
            for (std::size_t b = a + 1; b < 8; ++b)
                mesh().links.push_back({corners[a], corners[b], 12e-4, aluminium});
        std::vector<std::uint32_t> all = engineNodes;
        weld(all, engineNodes, 3, 0.45, 6e-4, aluminium);
        // Engine mounts to the rails.
        const std::array<std::uint32_t, 4> mounts{corners[0], corners[1], corners[2], corners[3]};
        weld(mounts, structureNodes, 2, 0.60, 2.5e-4, highStrength);
        for (const std::uint32_t node : engineNodes)
            mesh().addedMass[node] += spec.powertrainMass / static_cast<double>(engineNodes.size());
    }

    // ----------------------------------------------------------------------------------------------------------- wheels

    void buildWheels() {
        const std::uint32_t tyre = part("tyres", PartKind::tyre, Surface::rubber, rubber, 0.012, {0.035f, 0.035f, 0.04f});
        const std::uint32_t rim = part("rims", PartKind::rim, Surface::metal, aluminium, 0.006, {0.78f, 0.79f, 0.82f});
        const std::size_t segments = 16;
        const double wheelMass = 14 + 22 * spec.wheelRadius;
        std::vector<std::uint32_t> anchors;
        for (std::uint32_t node = 0; node < mesh().nodes.size(); ++node)
            if (mesh().nodes[node].z < spec.groundClearance + 0.42 && !(mesh().flags[node] & nodeWheel))
                anchors.push_back(node);
        std::size_t wheel = 0;
        for (const double axle : {sFrontAxle, sRearAxle})
            for (const double side : {1.0, -1.0}) {
                const Vec3 centre{-axle, side * spec.track / 2, spec.wheelRadius};
                vehicle.wheelCentres[wheel++] = centre;
                std::array<std::vector<std::uint32_t>, 2> outer, inner;
                std::array<std::uint32_t, 2> hub{};
                std::vector<std::uint32_t> created;
                for (std::size_t face = 0; face < 2; ++face) {
                    const double y = centre.y + (face == 0 ? -0.5 : 0.5) * spec.wheelWidth;
                    for (std::size_t k = 0; k < segments; ++k) {
                        const double angle = 2 * pi * static_cast<double>(k) / static_cast<double>(segments);
                        const double c = std::cos(angle), sn = std::sin(angle);
                        outer[face].push_back(mesh().addNode({centre.x + spec.wheelRadius * c, y, centre.z + spec.wheelRadius * sn}, nodeWheel));
                        inner[face].push_back(mesh().addNode({centre.x + 0.62 * spec.wheelRadius * c, y, centre.z + 0.62 * spec.wheelRadius * sn}, nodeWheel));
                    }
                    hub[face] = mesh().addNode({centre.x, y, centre.z}, nodeWheel);
                    created.insert(created.end(), outer[face].begin(), outer[face].end());
                    created.insert(created.end(), inner[face].begin(), inner[face].end());
                    created.push_back(hub[face]);
                }
                for (std::size_t k = 0; k < segments; ++k) {
                    const std::size_t next = (k + 1) % segments;
                    triangle(outer[0][k], outer[0][next], outer[1][next], tyre, centre);
                    triangle(outer[0][k], outer[1][next], outer[1][k], tyre, centre);
                    for (std::size_t face = 0; face < 2; ++face) {
                        const Vec3 inside = centre;
                        triangle(outer[face][k], outer[face][next], inner[face][next], tyre, inside);
                        triangle(outer[face][k], inner[face][next], inner[face][k], tyre, inside);
                        triangle(inner[face][k], inner[face][next], hub[face], rim, inside);
                    }
                    // Spokes and a cross brace keep the wheel round.
                    mesh().links.push_back({outer[0][k], hub[1], 2e-4, aluminium});
                    mesh().links.push_back({outer[1][k], hub[0], 2e-4, aluminium});
                }
                mesh().links.push_back({hub[0], hub[1], 8e-4, highStrength});
                for (const std::uint32_t node : created)
                    mesh().addedMass[node] += wheelMass / static_cast<double>(created.size());
                // Suspension arms to the nearest structure under the body; rods from the inner rim keep the wheel pointing
                // straight.
                weld(hub, anchors, 4, 0.75, 3e-4, highStrength);
                const std::size_t innerFace = side > 0 ? 0 : 1;
                const std::array<std::uint32_t, 4> rods{inner[innerFace][0], inner[innerFace][segments / 4], inner[innerFace][segments / 2],
                                                        inner[innerFace][3 * segments / 4]};
                weld(rods, anchors, 2, 0.75, 2e-4, highStrength);
                wheelMassTotal += wheelMass;
            }
    }

    // ------------------------------------------------------------------------------------------------- mass and seating

    void distributeMass() {
        const double structural = mesh().totalMass();
        const double remaining = std::max(0.0, spec.mass - structural);
        // Trim, fluids, seats and equipment ride on the body behind the front structure.
        std::vector<std::uint32_t> carriers;
        for (const std::uint32_t node : shellNodes) {
            const double s = -mesh().nodes[node].x;
            if (s > sCowl - 0.2 && s < spec.length - 0.25 && mesh().nodes[node].z < beltLine)
                carriers.push_back(node);
        }
        for (const std::uint32_t node : carriers)
            mesh().addedMass[node] += remaining / static_cast<double>(carriers.size());
    }

    /// The glazing, pane by pane, from the glass of the shell.
    void buildPanes() {
        std::array<Pane, paneKindCount> panes;
        for (int kind = 0; kind < paneKindCount; ++kind)
            panes[static_cast<std::size_t>(kind)].kind = static_cast<PaneKind>(kind);
        panes[0].laminated = true;
        for (std::uint32_t t = 0; t < mesh().triangles.size(); ++t) {
            const Triangle& triangle = mesh().triangles[t];
            const Part& part = mesh().parts[triangle.part];
            if (part.kind != PartKind::glass)
                continue;
            const Vec3 centroid = (mesh().nodes[triangle.nodes[0]] + mesh().nodes[triangle.nodes[1]] + mesh().nodes[triangle.nodes[2]]) / 3.0;
            PaneKind kind = PaneKind::windscreen;
            if (part.name == "rear window")
                kind = PaneKind::rearWindow;
            else if (part.name == "side windows")
                kind = -centroid.x < sBPillar ? (centroid.y > 0 ? PaneKind::frontLeft : PaneKind::frontRight)
                                              : (centroid.y > 0 ? PaneKind::rearLeft : PaneKind::rearRight);
            panes[static_cast<std::size_t>(kind)].triangles.push_back(t);
        }
        const Vec3 inside{-sBPillar, 0, beltLine};
        for (Pane& pane : panes) {
            if (pane.triangles.empty())
                continue;
            // The rectangle that frames the glass, in its mean plane.
            Vec3 normal, sum;
            std::vector<std::uint32_t> nodes;
            for (const std::uint32_t t : pane.triangles) {
                const auto& n = mesh().triangles[t].nodes;
                normal += cross(mesh().nodes[n[1]] - mesh().nodes[n[0]], mesh().nodes[n[2]] - mesh().nodes[n[0]]);
                nodes.insert(nodes.end(), n.begin(), n.end());
            }
            for (const std::uint32_t node : nodes)
                sum += mesh().nodes[node];
            const Vec3 middle = sum / static_cast<double>(nodes.size());
            pane.outward = normalized(normal, Vec3{0, 0, 1});
            if (dot(pane.outward, middle - inside) < 0)
                pane.outward = pane.outward * -1.0;
            pane.across = normalized(cross(Vec3{0, 0, 1}, pane.outward), Vec3{0, 1, 0});
            pane.up = cross(pane.outward, pane.across);
            double lowAcross = 1e9, highAcross = -1e9, lowUp = 1e9, highUp = -1e9;
            for (const std::uint32_t node : nodes) {
                const Vec3 d = mesh().nodes[node] - middle;
                lowAcross = std::min(lowAcross, dot(d, pane.across));
                highAcross = std::max(highAcross, dot(d, pane.across));
                lowUp = std::min(lowUp, dot(d, pane.up));
                highUp = std::max(highUp, dot(d, pane.up));
            }
            pane.centre = middle + pane.across * (0.5 * (lowAcross + highAcross)) + pane.up * (0.5 * (lowUp + highUp));
            pane.halfAcross = 0.5 * (highAcross - lowAcross);
            pane.halfUp = 0.5 * (highUp - lowUp);
            vehicle.panes.push_back(std::move(pane));
        }
    }

    void buildSeats() {
        const double floorZ = spec.groundClearance + 0.03;
        const double seatHeight = std::clamp(0.27 + 0.28 * (spec.height - 1.45), 0.25, 0.45);
        const double sH = sCowl + 0.94;
        for (const double side : {1.0, -1.0}) {
            Seat seat;
            seat.side = side;
            seat.hPoint = {-sH, side * 0.37 * spec.width / 1.8, floorZ + seatHeight};
            seat.backAngle = degrees(22);
            seat.hasSteeringWheel = side > 0;
            seat.steeringWheel = {-(sH - 0.47), seat.hPoint.y, seat.hPoint.z + 0.36};
            seat.dRing = {-(sH + 0.42), side * (halfWidth(sH) - 0.10), seat.hPoint.z + 0.62};
            seat.buckle = {-(sH + 0.04), seat.hPoint.y - side * 0.23, seat.hPoint.z - 0.08};
            seat.lapAnchor = {-(sH + 0.04), seat.hPoint.y + side * 0.25, seat.hPoint.z - 0.10};
            seat.kneeBolsterX = -(sH - 0.62);
            seat.toePanX = -(sH - 0.98);
            seat.floorZ = floorZ;
            vehicle.seats.push_back(seat);
        }
        // The rear bench: what its occupants meet in front of them is the back of the front seats.
        const double sRear = sH + 0.86;
        for (const double side : {1.0, -1.0}) {
            Seat seat;
            seat.side = side;
            seat.row = 1;
            seat.hPoint = {-sRear, side * 0.35 * spec.width / 1.8, floorZ + seatHeight + 0.03};
            seat.backAngle = degrees(25);
            seat.dRing = {-(sRear + 0.40), side * (halfWidth(sRear) - 0.10), seat.hPoint.z + 0.60};
            seat.buckle = {-(sRear + 0.04), seat.hPoint.y - side * 0.23, seat.hPoint.z - 0.08};
            seat.lapAnchor = {-(sRear + 0.04), seat.hPoint.y + side * 0.25, seat.hPoint.z - 0.10};
            seat.kneeBolsterX = -(sH + 0.30);
            seat.toePanX = -(sH - 0.05);
            seat.floorZ = floorZ;
            vehicle.seats.push_back(seat);
        }
    }

    VehicleSpec spec;
    double h;
    double minimumHeight;
    Vehicle vehicle;
    double sCowl = 0, sRoofStart = 0, sRoofEnd = 0, sDeck = 0, beltLine = 0, sFrontAxle = 0, sRearAxle = 0, sBPillar = 0;
    double wheelMassTotal = 0;
    std::vector<std::uint32_t> shellNodes, structureNodes, firewallNodes, engineNodes;
};

}  // namespace

Vehicle buildVehicle(const VehicleSpec& spec) {
    return Builder(spec).build();
}

}  // namespace impactsim
