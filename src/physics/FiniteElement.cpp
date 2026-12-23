// SPDX-License-Identifier: Apache-2.0
// Explicit finite elements for thin sheet metal.
//
// Membrane: constant-strain triangles in a total Lagrangian formulation. The Green-Lagrange strain is measured in the
// reference plane of each element, so rigid rotations of any size produce no strain; the material is elastoplastic in plane
// stress with von Mises yielding, linear isotropic hardening and a radial return.
// Bending: a hinge across each interior edge carries a moment proportional to the change of the dihedral angle, limited by
// the plastic moment of the sheet. This is where a crumpling panel folds.
// Bars: welds, mounts and suspension arms are elastoplastic two-node bars.
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim::physics {

namespace {

struct Element {
    std::array<std::uint32_t, 3> n{};
    double i00 = 0, i01 = 0, i11 = 0;  ///< inverse of the reference edge matrix (upper triangular)
    double volume = 0;                 ///< reference area times thickness
    double area = 0;
    double modulus = 0;                ///< E / (1 - nu²)
    double poisson = 0;
    double shear = 0;
    double young = 0;
    double yield = 0;
    double hardening = 0;
    double failureStrain = 1e30;
    double p11 = 0, p22 = 0, p12 = 0;  ///< plastic strain (the shear as engineering strain)
    double plastic = 0;                ///< effective plastic strain
    double stress = 0;                 ///< von Mises stress
    bool brittle = false;
    bool failed = false;
};

struct Hinge {
    std::array<std::uint32_t, 4> n{};  ///< the two nodes opposite the edge, then the edge
    std::array<std::uint32_t, 2> element{};
    double rest = 0;
    double stiffness = 0;  ///< N m per radian
    double limit = 0;      ///< plastic moment, N m
    double plastic = 0;
    double previous = 0;
};

struct Damper {
    std::uint32_t a = 0, b = 0;
    double coefficient = 0;
};

/// Dihedral angle of a hinge (zero when flat) and the vectors u such that the gradient of the angle at node i is -u[i].
bool hingeAngle(const Vec3& x1, const Vec3& x2, const Vec3& x3, const Vec3& x4, double& angle, std::array<Vec3, 4>& u) {
    const Vec3 e = x4 - x3;
    const double l = length(e);
    const Vec3 n1 = cross(x1 - x3, x1 - x4);
    const Vec3 n2 = cross(x2 - x4, x2 - x3);
    const double s1 = lengthSquared(n1), s2 = lengthSquared(n2);
    if (l < 1e-9 || s1 < 1e-18 || s2 < 1e-18)
        return false;
    const Vec3 unit = e / l;
    angle = std::atan2(dot(cross(n1, n2), unit) / std::sqrt(s1 * s2), dot(n1, n2) / std::sqrt(s1 * s2));
    u[0] = n1 * (l / s1);
    u[1] = n2 * (l / s2);
    u[2] = n1 * (dot(x1 - x4, unit) / s1) + n2 * (dot(x2 - x4, unit) / s2);
    u[3] = n1 * (-dot(x1 - x3, unit) / s1) + n2 * (-dot(x2 - x3, unit) / s2);
    return true;
}

class FiniteElementSolver final : public ExplicitSolver {
public:
    FiniteElementSolver(const Mesh& mesh, const SolverOptions& solverOptions) : ExplicitSolver(mesh, solverOptions) {
        std::vector<double> nodalStiffness(mesh.nodes.size(), 0.0);
        elements.reserve(mesh.triangles.size());
        for (const Triangle& triangle : mesh.triangles) {
            const Part& part = mesh.parts[triangle.part];
            const Material& material = mesh.materials[part.material];
            const Vec3& p0 = mesh.nodes[triangle.nodes[0]];
            const Vec3 e1 = mesh.nodes[triangle.nodes[1]] - p0, e2 = mesh.nodes[triangle.nodes[2]] - p0;
            const Vec3 normal = cross(e1, e2);
            const double doubleArea = length(normal);
            const Vec3 a = normalized(e1);
            const Vec3 b = cross(normal / doubleArea, a);
            const double a11 = length(e1), a12 = dot(e2, a), a22 = dot(e2, b);
            Element element;
            element.n = triangle.nodes;
            element.i00 = 1.0 / a11;
            element.i01 = -a12 / (a11 * a22);
            element.i11 = 1.0 / a22;
            element.area = 0.5 * doubleArea;
            element.volume = element.area * part.thickness;
            element.poisson = material.poisson;
            element.young = material.young;
            element.modulus = material.young / (1 - material.poisson * material.poisson);
            element.shear = material.young / (2 * (1 + material.poisson));
            element.yield = material.yieldStress;
            element.hardening = material.hardeningModulus;
            element.failureStrain = material.failureStrain;
            element.brittle = material.brittle;
            elements.push_back(element);
            // The highest frequency of a triangle follows its smallest height.
            const double longest = std::max({a11, length(e2), length(e2 - e1)});
            const double height = doubleArea / longest;
            const double stiffness = element.modulus * element.volume / (height * height);
            for (const std::uint32_t node : triangle.nodes)
                nodalStiffness[node] += stiffness / 3.0;
        }

        const std::vector<Edge> edges = buildEdges(mesh);
        for (const Edge& edge : edges) {
            if (edge.count != 2)
                continue;
            const Part& partA = mesh.parts[mesh.triangles[edge.triangle[0]].part];
            const Part& partB = mesh.parts[mesh.triangles[edge.triangle[1]].part];
            const Material& materialA = mesh.materials[partA.material];
            const Material& materialB = mesh.materials[partB.material];
            const double thickness = 0.5 * (partA.thickness + partB.thickness);
            const double young = 0.5 * (materialA.young + materialB.young);
            const double poisson = 0.5 * (materialA.poisson + materialB.poisson);
            const double yield = std::min(materialA.yieldStress, materialB.yieldStress);
            const double l = length(mesh.nodes[edge.b] - mesh.nodes[edge.a]);
            const double height = 2.0 * (elements[edge.triangle[0]].area + elements[edge.triangle[1]].area) / (3.0 * l);
            Hinge hinge;
            hinge.n = {edge.opposite[0], edge.opposite[1], edge.a, edge.b};
            hinge.element = edge.triangle;
            hinge.stiffness = young * thickness * thickness * thickness / (12 * (1 - poisson * poisson)) * l / height;
            hinge.limit = yield * thickness * thickness / 4 * l;
            std::array<Vec3, 4> u;
            if (!hingeAngle(mesh.nodes[hinge.n[0]], mesh.nodes[hinge.n[1]], mesh.nodes[hinge.n[2]], mesh.nodes[hinge.n[3]], hinge.rest, u))
                continue;
            hinge.previous = hinge.rest;
            hinges.push_back(hinge);
            // A moment K over a lever of one height: a stiffness K / height² at the opposite nodes.
            const double stiffness = hinge.stiffness / (height * height) * static_cast<double>(hingeCycle * hingeCycle);
            for (const std::uint32_t node : hinge.n)
                nodalStiffness[node] += stiffness;
        }

        for (const Link& link : mesh.links) {
            const Material& material = mesh.materials[link.material];
            Bar bar;
            bar.a = link.a;
            bar.b = link.b;
            bar.rest = length(mesh.nodes[link.b] - mesh.nodes[link.a]);
            bar.stiffness = std::min(material.young * link.area / bar.rest, maximumLinkStiffness);
            bar.yield = material.yieldStress * link.area;
            bar.hardening = material.hardeningModulus * link.area / bar.rest;
            bar.section = link.area;
            bars.push_back(bar);
            nodalStiffness[link.a] += bar.stiffness / 2;
            nodalStiffness[link.b] += bar.stiffness / 2;
        }

        initialise(mesh, nodalStiffness);

        // A light dashpot along each edge damps the highest modes of the mesh, which carry no physical meaning.
        for (const Edge& edge : edges) {
            const EdgeSection section = edgeSection(mesh, edge);
            const double reduced = mass[edge.a] * mass[edge.b] / (mass[edge.a] + mass[edge.b]);
            dampers.push_back({edge.a, edge.b, options.damping * 2 * std::sqrt(section.stiffness * reduced)});
        }
        for (Bar& bar : bars) {
            const double reduced = mass[bar.a] * mass[bar.b] / (mass[bar.a] + mass[bar.b]);
            bar.damper = options.damping * 2 * std::sqrt(bar.stiffness * reduced);
        }
        hingeForce.assign(x.size(), Vec3{});
        nodeArea.assign(x.size(), 0.0);
        for (const Element& element : elements)
            for (const std::uint32_t node : element.n)
                nodeArea[node] += element.area;
    }

    void release(std::span<const std::uint32_t> triangles) override {
        StructuralSolver::release(triangles);
        for (const std::uint32_t triangle : triangles)
            if (triangle < elements.size()) {
                elements[triangle].failed = true;
                elements[triangle].stress = 0;
            }
    }

    void nodalFields(std::span<float> plasticStrain, std::span<float> stress) const override {
        std::ranges::fill(plasticStrain, 0.0f);
        std::ranges::fill(stress, 0.0f);
        for (const Element& element : elements)
            for (const std::uint32_t node : element.n) {
                const auto weight = static_cast<float>(element.area / nodeArea[node]);
                plasticStrain[node] += weight * static_cast<float>(element.plastic);
                stress[node] += weight * static_cast<float>(element.stress);
            }
        for (const Bar& bar : bars)
            for (const std::uint32_t node : {bar.a, bar.b})
                if (nodeArea[node] <= 0) {
                    plasticStrain[node] = std::max(plasticStrain[node], static_cast<float>(bar.worked / bar.rest));
                    stress[node] = std::max(stress[node], static_cast<float>(std::abs(bar.force) / bar.section));
                }
    }

protected:
    double internalForces() override {
        double elastic = 0, plasticWork = 0, dampingWork = 0;

        for (std::size_t index = 0; index < elements.size(); ++index) {
            Element& e = elements[index];
            if (e.failed)
                continue;
            const Vec3& x0n = x[e.n[0]];
            const Vec3 d1 = x[e.n[1]] - x0n, d2 = x[e.n[2]] - x0n;
            // Deformation gradient (3x2) and Green-Lagrange strain.
            const Vec3 f1 = d1 * e.i00;
            const Vec3 f2 = d1 * e.i01 + d2 * e.i11;
            const double e11 = 0.5 * (dot(f1, f1) - 1), e22 = 0.5 * (dot(f2, f2) - 1), g12 = dot(f1, f2);
            if (e.brittle) {
                const double mean = 0.5 * (e11 + e22);
                const double principal = mean + std::sqrt(0.25 * (e11 - e22) * (e11 - e22) + 0.25 * g12 * g12);
                if (principal > e.failureStrain) {
                    e.failed = true;
                    e.stress = 0;
                    failure[index] = static_cast<float>(now);
                    continue;
                }
            }
            // Trial stress from the elastic part of the strain.
            const double a11 = e11 - e.p11, a22 = e22 - e.p22, a12 = g12 - e.p12;
            double s11 = e.modulus * (a11 + e.poisson * a22);
            double s22 = e.modulus * (a22 + e.poisson * a11);
            double s12 = e.shear * a12;
            double mises = std::sqrt(s11 * s11 - s11 * s22 + s22 * s22 + 3 * s12 * s12);
            const double limit = e.yield + e.hardening * e.plastic;
            if (mises > limit) {
                // Radial return: the stress is scaled back to the yield surface and the difference becomes plastic strain.
                const double flow = (mises - limit) / (3 * e.shear + e.hardening);
                const double scale = (limit + e.hardening * flow) / mises;
                const double r11 = s11 * (1 - scale), r22 = s22 * (1 - scale), r12 = s12 * (1 - scale);
                e.p11 += (r11 - e.poisson * r22) / e.young;
                e.p22 += (r22 - e.poisson * r11) / e.young;
                e.p12 += r12 / e.shear;
                e.plastic += flow;
                // What the return removes from the strain energy is what plastic flow dissipated.
                plasticWork += 0.5 * e.volume * (1 - scale * scale) *
                               (s11 * (s11 - e.poisson * s22) / e.young + s22 * (s22 - e.poisson * s11) / e.young + s12 * s12 / e.shear);
                s11 *= scale;
                s22 *= scale;
                s12 *= scale;
                mises *= scale;
                if (!e.brittle && e.plastic > e.failureStrain) {
                    e.failed = true;
                    failure[index] = static_cast<float>(now);
                    continue;
                }
            }
            e.stress = mises;
            elastic += 0.5 * e.volume * (s11 * (s11 - e.poisson * s22) / e.young + s22 * (s22 - e.poisson * s11) / e.young + s12 * s12 / e.shear);
            // First Piola-Kirchhoff stress and nodal forces.
            const Vec3 p1 = f1 * s11 + f2 * s12;
            const Vec3 p2 = f1 * s12 + f2 * s22;
            const Vec3 h1 = (p1 * e.i00 + p2 * e.i01) * -e.volume;
            const Vec3 h2 = p2 * (e.i11 * -e.volume);
            f[e.n[1]] += h1;
            f[e.n[2]] += h2;
            f[e.n[0]] -= h1 + h2;
        }

        // Bending is far softer than the membrane: the hinge forces are computed every few steps and held in between.
        if (hingeAge++ % hingeCycle == 0) {
            std::ranges::fill(hingeForce, Vec3{});
            hingeElastic = 0;
            std::array<Vec3, 4> u;
            for (Hinge& hinge : hinges) {
                if (elements[hinge.element[0]].failed || elements[hinge.element[1]].failed)
                    continue;
                double angle = 0;
                if (!hingeAngle(x[hinge.n[0]], x[hinge.n[1]], x[hinge.n[2]], x[hinge.n[3]], angle, u))
                    continue;
                // The angle is followed through half turns, so that a panel folded flat keeps folding the same way.
                angle += 2 * pi * std::round((hinge.previous - angle) / (2 * pi));
                hinge.previous = angle;
                double moment = hinge.stiffness * (angle - hinge.rest - hinge.plastic);
                if (std::abs(moment) > hinge.limit) {
                    const double sign = moment > 0 ? 1.0 : -1.0;
                    const double flow = (std::abs(moment) - hinge.limit) / hinge.stiffness;
                    hinge.plastic += sign * flow;
                    plasticWork += 0.5 * (moment * moment - hinge.limit * hinge.limit) / hinge.stiffness;
                    moment = sign * hinge.limit;
                }
                hingeElastic += 0.5 * moment * moment / hinge.stiffness;
                for (std::size_t k = 0; k < 4; ++k)
                    hingeForce[hinge.n[k]] += u[k] * moment;
            }
        }
        elastic += hingeElastic;
        for (std::size_t i = 0; i < f.size(); ++i)
            f[i] += hingeForce[i];

        const BarEnergies barEnergies = applyBars(bars, x, v, f, dt, now, failure);
        elastic += barEnergies.elastic;
        plasticWork += barEnergies.plasticWork;
        dampingWork += barEnergies.dampingWork;

        for (const Damper& damper : dampers) {
            const Vec3 d = x[damper.b] - x[damper.a];
            const double l2 = lengthSquared(d);
            if (l2 < 1e-18)
                continue;
            const double rate = dot(v[damper.b] - v[damper.a], d) / l2;  // closing rate over length
            const Vec3 force = d * (damper.coefficient * rate);
            dampingWork += damper.coefficient * rate * rate * l2 * dt;
            f[damper.a] += force;
            f[damper.b] -= force;
        }

        energy.plastic += plasticWork;
        energy.damping += dampingWork;
        return elastic;
    }

private:
    std::vector<Element> elements;
    std::vector<Hinge> hinges;
    std::vector<Bar> bars;
    std::vector<Damper> dampers;
    std::vector<double> nodeArea;
    std::vector<Vec3> hingeForce;
    double hingeElastic = 0;
    std::size_t hingeAge = 0;
    static constexpr std::size_t hingeCycle = 1;
};

}  // namespace

std::unique_ptr<StructuralSolver> makeFiniteElementSolver(const Mesh& mesh, const SolverOptions& options) {
    return std::make_unique<FiniteElementSolver>(mesh, options);
}

}  // namespace impactsim::physics
