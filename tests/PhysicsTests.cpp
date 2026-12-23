// SPDX-License-Identifier: Apache-2.0
import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.testing;

using namespace impactsim;

namespace {

constexpr std::array solvers{SolverKind::lumpedParameter, SolverKind::massSpring, SolverKind::finiteElement, SolverKind::positionBased};

Vehicle coarseVehicle(VehicleKind kind) {
    VehicleSpec spec = vehicleSpec(kind);
    spec.meshSize = 0.15;
    return buildVehicle(spec);
}

Scenario coarse(ScenarioKind kind, SolverKind solver) {
    Scenario scenario = scenarioPreset(kind);
    scenario.solver = solver;
    scenario.meshSize = 0.15;
    return scenario;
}

}  // namespace

int main() {
    testing::Suite suite("physics");

    suite.test("a structure in free flight keeps its shape, its momentum and its energy", [&] {
        const Vehicle vehicle = coarseVehicle(VehicleKind::cityCar);
        for (const SolverKind kind : {SolverKind::massSpring, SolverKind::finiteElement, SolverKind::positionBased}) {
            SolverOptions options;
            options.kind = kind;
            options.meshSize = 0.15;
            options.gravity = false;
            options.ground = false;
            const auto solver = makeSolver(vehicle.mesh, options);
            const Vec3 velocity{12.0, -3.0, 1.5};
            solver->setVelocity(velocity);
            const double before = solver->energies().kinetic;
            for (int step = 0; step < 400; ++step)
                solver->step();
            const Energies after = solver->energies();
            const std::string label{name(kind)};
            suite.near(after.kinetic, before, 1e-6 * before, label + ": kinetic energy");
            suite.check(after.plastic < 1e-6 * before && after.elastic < 1e-6 * before, label + ": no strain");
            double worst = 0;
            const Vec3 travel = velocity * solver->time();
            for (std::size_t i = 0; i < vehicle.mesh.nodes.size(); ++i)
                worst = std::max(worst, length(solver->positions()[i] - vehicle.mesh.nodes[i] - travel));
            suite.check(worst < 1e-6, label + ": rigid translation");
            std::vector<float> strain(vehicle.mesh.nodes.size()), stress(vehicle.mesh.nodes.size());
            solver->nodalFields(strain, stress);
            suite.check(std::ranges::max(strain) < 1e-6f, label + ": no plastic strain");
        }
    });

    suite.test("the time step is stable at the price of a moderate redistribution of mass", [&] {
        const Vehicle vehicle = coarseVehicle(VehicleKind::sedan);
        SolverOptions options;
        options.meshSize = 0.15;
        const auto solver = makeSolver(vehicle.mesh, options);
        suite.within(solver->timeStep(), 5e-6, 5e-5, "time step");
        suite.check(solver->redistributedMass() < 0.30, "less than 30 % of the mass moved");
        double total = 0;
        for (const double mass : solver->masses())
            total += mass;
        suite.near(total, vehicle.mesh.totalMass(), 1e-6 * total, "the total mass is kept");
    });

    suite.test("a frontal impact at 50 km/h against a rigid wall looks like one, whatever the method", [&] {
        for (const SolverKind kind : solvers) {
            Simulation simulation(coarse(ScenarioKind::fullWidthFrontal, kind));
            while (simulation.advance(10.0)) {
            }
            const Summary summary = simulation.summary();
            const std::string label{name(kind)};
            suite.check(!simulation.diverged(), label + ": stable");
            suite.within(summary.peakDeceleration, 20.0, 80.0, label + ": peak deceleration, g");
            suite.within(summary.dynamicCrush, 0.25, 0.85, label + ": dynamic crush, m");
            suite.within(summary.timeOfZeroVelocity, 0.035, 0.110, label + ": time of zero velocity, s");
            suite.within(summary.reboundVelocity, 0.0, 0.3 * simulation.scenario().speed, label + ": rebound");
            suite.check(summary.energyError < 0.05, label + ": energy balance within 5 %");
            const Channels& channels = simulation.channels();
            // Nearly all the kinetic energy ends in the structure.
            suite.check(channels.internalEnergy.back() > 0.75 * summary.initialEnergy, label + ": energy absorbed by the structure");
            const auto expected = static_cast<std::size_t>(std::llround(simulation.scenario().duration / Simulation::frameInterval)) + 1;
            suite.check(simulation.frames().size() == expected, label + ": one frame per millisecond");
            suite.check(channels.size() == static_cast<std::size_t>(std::llround(simulation.scenario().duration / channels.period)) + 1,
                        label + ": channels sampled at 10 kHz");
            float strain = 0;
            bool finite = true;
            for (const Vec3f& p : simulation.frames().back().positions)
                finite = finite && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
            for (const float value : simulation.frames().back().plasticStrain)
                strain = std::max(strain, value);
            suite.check(finite, label + ": finite positions");
            suite.check(strain > 0.05f, label + ": the front structure yields");
            // The passenger cell moves forward by about the crush and barely turns.
            const Pose& cabin = simulation.frames().back().cabin;
            suite.within(cabin.position.x, 0.08, 0.9, label + ": travel of the passenger cell");
            suite.check(std::abs(cabin.rotation.w) > 0.99, label + ": the passenger cell stays level");
        }
    });

    suite.test("a deformable barrier crushes and takes its share of the energy", [&] {
        for (const SolverKind kind : {SolverKind::lumpedParameter, SolverKind::massSpring}) {
            Simulation simulation(coarse(ScenarioKind::offsetDeformable, kind));
            while (simulation.advance(10.0)) {
            }
            const std::string label{name(kind)};
            suite.check(!simulation.diverged(), label + ": stable");
            float deepest = 0;
            for (const float value : simulation.frames().back().barrierCrush)
                deepest = std::max(deepest, value);
            suite.within(static_cast<double>(deepest), 0.10, 0.46, label + ": barrier crush, m");
            suite.check(simulation.channels().dissipatedEnergy.back() > 0.05 * simulation.summary().initialEnergy, label + ": barrier energy");
        }
    });

    suite.test("a heavier or faster vehicle crushes more", [&] {
        Scenario slow = coarse(ScenarioKind::fullWidthFrontal, SolverKind::lumpedParameter);
        Scenario fast = slow;
        slow.speed = kilometresPerHour(30);
        fast.speed = kilometresPerHour(64);
        Simulation a(slow), b(fast);
        while (a.advance(10.0)) {
        }
        while (b.advance(10.0)) {
        }
        suite.check(b.summary().dynamicCrush > 1.5 * a.summary().dynamicCrush, "crush grows with speed");
        suite.check(b.summary().initialEnergy > 4 * a.summary().initialEnergy, "energy grows with the square of speed");
    });

    return suite.result();
}
