// SPDX-License-Identifier: Apache-2.0
import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.occupant;
import impactsim.testing;

using namespace impactsim;

namespace {

Simulation run(Scenario scenario) {
    scenario.solver = SolverKind::lumpedParameter;
    scenario.meshSize = 0.15;
    Simulation simulation(scenario);
    while (simulation.advance(10.0)) {
    }
    return simulation;
}

Injuries injuriesOf(const Simulation& simulation, std::size_t seat, const OccupantSetup& setup) {
    Occupant occupant(simulation.scene(), seat, setup);
    occupant.follow(simulation.frames());
    return occupant.injuries();
}

}  // namespace

int main() {
    testing::Suite suite("occupant");

    suite.test("the dummy has the mass of the Hybrid III 50th percentile male", [&] {
        double mass = 0;
        for (const BodyShape& shape : dummyShapes())
            mass += shape.mass;
        suite.near(mass, 77.7, 0.1, "mass, kg");
    });

    suite.test("a dummy sits still in a vehicle at rest", [&] {
        Scenario scenario = scenarioPreset(ScenarioKind::fullWidthFrontal);
        scenario.speed = 0;
        scenario.duration = 0.10;
        const Simulation simulation = run(scenario);
        for (const std::size_t seat : {0uz, 1uz}) {
            Occupant occupant(simulation.scene(), seat, {});
            occupant.follow(simulation.frames());
            suite.check(occupant.frames().size() == simulation.frames().size(), "one frame for each frame of the structure");
            double moved = 0;
            for (std::size_t body = 0; body < bodyCount; ++body)
                moved = std::max(moved, length(occupant.frames().back().bodies[body].position - occupant.frames().front().bodies[body].position));
            suite.check(moved < 0.04, std::format("settles within 4 cm (moved {:.3f} m)", moved));
            const Injuries injuries = occupant.injuries();
            suite.check(injuries.headPeak < 4.0, std::format("no load on the head (peak {:.1f} g)", injuries.headPeak));
            suite.check(occupant.fireTime() < 0, "the airbag does not fire");
        }
    });

    suite.test("restraints decide the outcome of a frontal impact at 50 km/h", [&] {
        const Simulation simulation = run(scenarioPreset(ScenarioKind::fullWidthFrontal));
        const Injuries restrained = injuriesOf(simulation, 0, {.present = true, .belted = true, .airbag = true});
        const Injuries unrestrained = injuriesOf(simulation, 0, {.present = true, .belted = false, .airbag = false});
        suite.within(restrained.hic15, 30.0, InjuryLimits::hic15, "HIC15, belted with an airbag");
        suite.within(restrained.chestClip, 10.0, InjuryLimits::chestClip, "chest acceleration, g");
        suite.within(restrained.chestDeflection, 0.010, InjuryLimits::chestDeflection, "chest deflection, m");
        suite.check(restrained.neckInjury < InjuryLimits::neckInjury, "Nij");
        suite.within(restrained.shoulderBeltPeak, 3000.0, 4600.0, "the load limiter holds the shoulder belt, N");
        suite.check(unrestrained.hic15 > 2 * restrained.hic15, "the head of an unrestrained driver fares worse");
        suite.check(unrestrained.hic15 > InjuryLimits::hic15, "and exceeds the limit");
        suite.check(std::max(unrestrained.femurLeft, unrestrained.femurRight) > 3 * std::max(restrained.femurLeft, restrained.femurRight) + 1000,
                    "the knees of an unrestrained driver load the femurs");
        suite.check(unrestrained.combinedRisk > restrained.combinedRisk, "the risk follows");

        Occupant occupant(simulation.scene(), 0, {});
        occupant.follow(simulation.frames());
        suite.within(occupant.fireTime(), 0.005, 0.030, "the restraints fire early in the impact, s");
        float bag = 0;
        for (const OccupantFrame& frame : occupant.frames())
            bag = std::max(bag, frame.airbagRadius);
        suite.check(bag > 0.25f, "the airbag inflates");
        suite.within(occupant.injuries().airbagPeak, 5e3, 80e3, "the dummy raises the pressure of the bag, Pa");
        bool finite = true;
        for (const OccupantFrame& frame : occupant.frames())
            for (const Pose& pose : frame.bodies)
                finite = finite && std::isfinite(pose.position.x) && std::isfinite(pose.rotation.w);
        suite.check(finite, "finite poses");
        const Injuries passenger = injuriesOf(simulation, 1, {});
        suite.within(passenger.hic15, 10.0, 1000.0, "HIC15 of the passenger");
    });

    suite.test("the airbag is a volume of gas that the dummy compresses", [&] {
        const Simulation simulation = run(scenarioPreset(ScenarioKind::fullWidthFrontal));
        const Injuries belted = injuriesOf(simulation, 0, {.present = true, .belted = true, .airbag = true});
        const Injuries unbelted = injuriesOf(simulation, 0, {.present = true, .belted = false, .airbag = true});
        const Injuries bare = injuriesOf(simulation, 0, {.present = true, .belted = false, .airbag = false});
        suite.check(unbelted.airbagPeak > 1.2 * belted.airbagPeak,
                    std::format("an unbelted driver loads the bag more ({:.0f} against {:.0f} kPa)", unbelted.airbagPeak / 1000, belted.airbagPeak / 1000));
        suite.check(unbelted.hic15 < 0.6 * bare.hic15, std::format("the bag spares the head of an unbelted driver (HIC15 {:.0f} against {:.0f})", unbelted.hic15, bare.hic15));
        suite.check(unbelted.neckInjury < bare.neckInjury, "and the neck");

        // Switched off, there is no bag: nothing drawn, no pressure.
        Occupant without(simulation.scene(), 0, {.present = true, .belted = true, .airbag = false});
        without.follow(simulation.frames());
        float drawn = 0;
        for (const OccupantFrame& frame : without.frames())
            drawn = std::max(drawn, frame.airbagRadius);
        suite.check(drawn == 0.0f, "an airbag switched off is not deployed");
        suite.check(without.injuries().airbagPeak == 0.0, "and holds no pressure");
        suite.within(without.fireTime(), 0.005, 0.030, "the pretensioner still fires, s");

        // Its vents empty it: long after the impact it has gone slack.
        Scenario longer = scenarioPreset(ScenarioKind::fullWidthFrontal);
        longer.duration = 0.30;
        const Simulation later = run(longer);
        Occupant driver(later.scene(), 0, {});
        driver.follow(later.frames());
        float fullest = 0;
        for (const OccupantFrame& frame : driver.frames())
            fullest = std::max(fullest, frame.airbagRadius);
        suite.check(driver.frames().back().airbagRadius < 0.97f * fullest,
                    std::format("the bag vents ({:.3f} m at its fullest, {:.3f} m after 300 ms)", fullest, driver.frames().back().airbagRadius));
        suite.check(driver.channels().airbagPressure.back() < 0.5 * driver.injuries().airbagPeak, "and its pressure falls");

        // The side airbag is switched off on its own.
        const Simulation side = run(scenarioPreset(ScenarioKind::sidePole));
        const Injuries cushioned = injuriesOf(side, 0, {.present = true, .belted = true, .airbag = true, .sideAirbag = true});
        const Injuries uncushioned = injuriesOf(side, 0, {.present = true, .belted = true, .airbag = true, .sideAirbag = false});
        suite.check(cushioned.hic15 < uncushioned.hic15, std::format("a side airbag spares the head against a pole (HIC15 {:.0f} against {:.0f})", cushioned.hic15, uncushioned.hic15));
    });

    suite.test("injury risk grows with the criterion", [&] {
        suite.check(chestInjuryRisk(0.020) < chestInjuryRisk(0.040) && chestInjuryRisk(0.040) < chestInjuryRisk(0.063), "chest");
        suite.within(chestInjuryRisk(0.063), 0.2, 0.7, "chest risk at the limit");
        suite.check(neckInjuryRisk(0.3) < neckInjuryRisk(1.0), "neck");
        suite.within(neckInjuryRisk(1.0), 0.15, 0.30, "neck risk at Nij 1");
        suite.check(femurInjuryRisk(2000) < femurInjuryRisk(10000), "femur");
        suite.within(femurInjuryRisk(10000), 0.25, 0.45, "femur risk at 10 kN");
    });

    return suite.result();
}
