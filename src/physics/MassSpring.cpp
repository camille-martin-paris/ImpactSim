// SPDX-License-Identifier: Apache-2.0
// A three-dimensional network of masses and elastoplastic links.
//
// Every edge of the triangulation is a bar whose section is that of the sheet it replaces; across each interior edge, a
// lighter bar joins the two opposite nodes and resists folding. Welds and mounts are bars too. The method is the oldest
// way to deform a structure cheaply: it has no notion of stress in a surface, only of force in a link.
module impactsim.physics;

import std;
import impactsim.core;
import impactsim.model;
import :internal;

namespace impactsim::physics {

namespace {

class MassSpringSolver final : public ExplicitSolver {
public:
    MassSpringSolver(const Mesh& mesh, const SolverOptions& solverOptions) : ExplicitSolver(mesh, solverOptions) {
        std::vector<double> nodalStiffness(mesh.nodes.size(), 0.0);
        const auto add = [&](Bar bar) {
            nodalStiffness[bar.a] += bar.stiffness / 2;
            nodalStiffness[bar.b] += bar.stiffness / 2;
            bars.push_back(bar);
        };
        for (const Edge& edge : buildEdges(mesh)) {
            const EdgeSection section = edgeSection(mesh, edge);
            Bar bar;
            bar.a = edge.a;
            bar.b = edge.b;
            bar.rest = length(mesh.nodes[edge.b] - mesh.nodes[edge.a]);
            bar.stiffness = section.stiffness;
            bar.yield = section.yield;
            bar.hardening = section.hardening;
            bar.section = section.section;
            if (section.brittle) {
                bar.failure = section.failure;
                bar.triangle = {edge.triangle[0], edge.count > 1 ? edge.triangle[1] : ~0u};
            }
            add(bar);
            if (edge.count == 2 && !section.brittle) {
                // The bar across the fold: it shortens when the two triangles close on each other.
                Bar fold;
                fold.a = edge.opposite[0];
                fold.b = edge.opposite[1];
                fold.rest = length(mesh.nodes[fold.b] - mesh.nodes[fold.a]);
                if (fold.rest < 1e-6)
                    continue;
                fold.stiffness = 0.10 * section.stiffness * bar.rest / fold.rest;
                fold.yield = 0.20 * section.yield;
                fold.hardening = 0.10 * section.hardening;
                fold.section = 0.10 * section.section;
                add(fold);
            }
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
            add(bar);
        }
        initialise(mesh, nodalStiffness);
        barCount.assign(x.size(), 0);
        for (Bar& bar : bars) {
            const double reduced = mass[bar.a] * mass[bar.b] / (mass[bar.a] + mass[bar.b]);
            bar.damper = options.damping * 2 * std::sqrt(bar.stiffness * reduced);
            ++barCount[bar.a];
            ++barCount[bar.b];
        }
    }

    void release(std::span<const std::uint32_t> triangles) override {
        StructuralSolver::release(triangles);
        releaseBars(bars, failure);
    }

    void nodalFields(std::span<float> plasticStrain, std::span<float> stress) const override {
        std::ranges::fill(plasticStrain, 0.0f);
        std::ranges::fill(stress, 0.0f);
        for (const Bar& bar : bars) {
            const auto strain = static_cast<float>(bar.worked / bar.rest);
            const auto barStress = static_cast<float>(std::abs(bar.force) / bar.section);
            for (const std::uint32_t node : {bar.a, bar.b}) {
                plasticStrain[node] += strain / static_cast<float>(barCount[node]);
                stress[node] += barStress / static_cast<float>(barCount[node]);
            }
        }
    }

protected:
    double internalForces() override {
        const BarEnergies energies = applyBars(bars, x, v, f, dt, now, failure);
        energy.plastic += energies.plasticWork;
        energy.damping += energies.dampingWork;
        return energies.elastic;
    }

private:
    std::vector<Bar> bars;
    std::vector<std::uint32_t> barCount;
};

}  // namespace

std::unique_ptr<StructuralSolver> makeMassSpringSolver(const Mesh& mesh, const SolverOptions& options) {
    return std::make_unique<MassSpringSolver>(mesh, options);
}

}  // namespace impactsim::physics
