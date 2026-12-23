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

    suite.test("a dummy leaves by an opening only: a window without its glass, a windscreen it tore", [&] {
        const float never = std::numeric_limits<float>::infinity();
        // Against a pole, the structure breaks the driver's window. A curtain keeps the head in; without it the head goes out.
        Simulation side = run(scenarioPreset(ScenarioKind::sidePole));
        const Glazing& glazing = side.glazing();
        std::size_t window = 0;
        while (window < glazing.panes.size() && glazing.panes[window].kind != PaneKind::frontLeft)
            ++window;
        suite.check(window < glazing.panes.size() && glazing.broken[window] < 0.05f, "the pole breaks the driver's window");
        Occupant kept(side.scene(), 0, {.present = true, .belted = true, .airbag = true, .sideAirbag = true});
        kept.follow(side.frames(), glazing.broken);
        Occupant out(side.scene(), 0, {.present = true, .belted = true, .airbag = true, .sideAirbag = false});
        out.follow(side.frames(), glazing.broken);
        suite.check(kept.injuries().ejection == 0, "with a curtain, nothing of the dummy leaves");
        suite.within(out.injuries().ejection, 0.03, 0.5, "without it, the head and little else goes through the opening");
        // Were the glass still whole, it would hold the dummy until the dummy broke it.
        Occupant behindGlass(side.scene(), 0, {.present = true, .belted = true, .airbag = true, .sideAirbag = false});
        behindGlass.follow(side.frames());
        suite.check(behindGlass.injuries().ejection == 0 || (!behindGlass.strikes().empty() && behindGlass.strikes().front().pane == window),
                    std::format("glass that the structure left whole holds until the dummy breaks it ({} strike(s))", behindGlass.strikes().size()));

        // Belted, the driver of a frontal impact does not reach the glass.
        Simulation frontal = run(scenarioPreset(ScenarioKind::fullWidthFrontal));
        Occupant belted(frontal.scene(), 0, {});
        belted.follow(frontal.frames(), frontal.glazing().broken);
        suite.check(belted.strikes().empty() && belted.injuries().ejection == 0, "belted: no glass broken, nothing outside");
        // Unbelted and without an airbag, the head stars the windscreen, which holds.
        Occupant loose(frontal.scene(), 0, {.present = true, .belted = false, .airbag = false});
        loose.follow(frontal.frames(), frontal.glazing().broken);
        suite.check(loose.strikes().size() == 1 && !loose.strikes().front().through, "unbelted at 50 km/h: the head cracks the windscreen");
        suite.check(loose.injuries().ejection == 0, "which holds");
        for (const GlassStrike& strike : loose.strikes())
            frontal.strike(strike.pane, strike.time, strike.where, strike.through);
        const Pane& windscreen = frontal.glazing().panes[loose.strikes().front().pane];
        std::size_t cracked = 0, gone = 0;
        for (const std::uint32_t triangle : windscreen.triangles) {
            cracked += frontal.glazing().cracked[triangle] < never;
            gone += frontal.glazing().gone[triangle] < never;
        }
        suite.check(windscreen.kind == PaneKind::windscreen && cracked > 0 && gone == 0, std::format("the glass is starred where the head hit ({} elements)", cracked));

        // At twice the speed the laminate tears and part of the dummy goes through.
        Scenario fast = scenarioPreset(ScenarioKind::fullWidthFrontal);
        fast.speed = kilometresPerHour(110);
        Simulation violent = run(fast);
        Occupant thrown(violent.scene(), 0, {.present = true, .belted = false, .airbag = false});
        thrown.follow(violent.frames(), violent.glazing().broken);
        const bool through = std::ranges::any_of(thrown.strikes(), &GlassStrike::through);
        suite.check(through, "unbelted at 110 km/h: the windscreen is torn");
        suite.within(thrown.injuries().ejection, 0.05, 1.0, "and part of the dummy is outside");
        for (const GlassStrike& strike : thrown.strikes())
            violent.strike(strike.pane, strike.time, strike.where, strike.through);
        gone = 0;
        for (const std::uint32_t triangle : violent.glazing().panes[thrown.strikes().front().pane].triangles)
            gone += violent.glazing().gone[triangle] < never;
        suite.check(gone > 0, std::format("through a hole in the glass ({} elements)", gone));
    });

    suite.test("child dummies: a six-year-old on a booster, a three-year-old in a seat with a harness", [&] {
        const auto massOf = [](DummyKind kind) {
            double mass = 0;
            for (const BodyShape& shape : dummyShapes(kind))
                mass += shape.mass;
            return mass;
        };
        suite.near(massOf(DummyKind::child6), 23.4, 0.1, "mass of the Hybrid III six-year-old, kg");
        suite.near(massOf(DummyKind::child3), 16.2, 0.1, "mass of the Hybrid III three-year-old, kg");
        suite.check(injuryLimits(DummyKind::child3).hic15 < injuryLimits(DummyKind::adult).hic15 &&
                        injuryLimits(DummyKind::child6).chestDeflection < injuryLimits(DummyKind::adult).chestDeflection &&
                        injuryLimits(DummyKind::child6).neckTension < injuryLimits(DummyKind::adult).neckTension,
                    "the limits of a child are lower than those of an adult");

        // At rest, every dummy stays where it was sat, in every seat it can take.
        Scenario still = scenarioPreset(ScenarioKind::fullWidthFrontal);
        still.speed = 0;
        still.duration = 0.10;
        const Simulation rest = run(still);
        suite.check(rest.scene().vehicle.seats.size() == 4, "four seats");
        for (const std::size_t seat : {1uz, 2uz, 3uz})
            for (const DummyKind kind : {DummyKind::adult, DummyKind::child6, DummyKind::child3}) {
                Occupant occupant(rest.scene(), seat, {.dummy = kind});
                occupant.follow(rest.frames());
                double moved = 0;
                for (std::size_t body = 0; body < bodyCount; ++body)
                    moved = std::max(moved, length(occupant.frames().back().bodies[body].position - occupant.frames().front().bodies[body].position));
                // The legs of a child hang and swing a little.
                suite.check(moved < (kind == DummyKind::adult ? 0.04 : 0.06), std::format("the {} dummy settles in seat {} (moved {:.3f} m)", name(kind), seat, moved));
                suite.check(occupant.injuries().headPeak < 4.0, std::format("without a load on its head (peak {:.1f} g)", occupant.injuries().headPeak));
                suite.check((occupant.frames().front().deviceHalf[0].x > 0) == (kind != DummyKind::adult), "a child sits on a cushion of its own");
                suite.check((occupant.frames().front().deviceHalf[1].x > 0) == (kind == DummyKind::child3), "and the youngest in a shell");
            }
        // A child is smaller: its head is lower than that of an adult in the same seat.
        const Occupant adult(rest.scene(), 2, {}), small(rest.scene(), 2, {.dummy = DummyKind::child6}), smallest(rest.scene(), 2, {.dummy = DummyKind::child3});
        const auto headOf = [](const Occupant& occupant) { return occupant.frames().front().bodies[static_cast<std::size_t>(BodyPart::head)].position.z; };
        suite.check(headOf(adult) > headOf(small) + 0.08 && headOf(small) > headOf(smallest), "an adult sits taller than a child of six on its booster, itself taller than a child of three");
        suite.check(Occupant(rest.scene(), 0, {.dummy = DummyKind::child3}).setup().dummy == DummyKind::adult, "the driver is an adult");
        suite.check(!Occupant(rest.scene(), 2, {}).setup().airbag && Occupant(rest.scene(), 1, {}).setup().airbag, "only the front seats have a frontal airbag");

        // In a frontal impact at 50 km/h, restrained children behind stay under their limits; loose, they do not.
        const Simulation impact = run(scenarioPreset(ScenarioKind::fullWidthFrontal));
        for (const auto& [seat, kind] : {std::pair{2uz, DummyKind::child6}, std::pair{3uz, DummyKind::child3}}) {
            const DummyLimits limit = injuryLimits(kind);
            const Injuries held = injuriesOf(impact, seat, {.dummy = kind});
            const Injuries loose = injuriesOf(impact, seat, {.belted = false, .dummy = kind});
            suite.within(held.hic15, 20.0, limit.hic15, std::format("HIC15 of the restrained {}", name(kind)));
            suite.within(held.chestClip, 15.0, limit.chestClip, "its chest acceleration, g");
            suite.within(held.chestDeflection, 0.005, limit.chestDeflection, "its chest deflection, m");
            suite.check(held.neckInjury < limit.neckInjury, std::format("its Nij ({:.2f})", held.neckInjury));
            suite.check(held.shoulderBeltPeak > 500, std::format("its belt or harness carries it ({:.1f} kN)", held.shoulderBeltPeak / 1000));
            suite.check(loose.hic15 > held.hic15 * 2 && loose.hic15 > limit.hic15, std::format("loose, its head hits the seat in front (HIC15 {:.0f} against {:.0f})", loose.hic15, held.hic15));
            suite.check(loose.combinedRisk > held.combinedRisk, "and its risk is higher");
        }
        // An adult behind is held by the belt alone.
        const Injuries rearAdult = injuriesOf(impact, 2, {});
        suite.within(rearAdult.hic15, 20.0, InjuryLimits::hic15, "HIC15 of a belted adult behind");
        suite.check(rearAdult.airbagPeak == 0, "without an airbag");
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
