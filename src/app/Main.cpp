// SPDX-License-Identifier: Apache-2.0
// The command line of ImpactSim.
import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.occupant;
import impactsim.render;

using namespace impactsim;

// The interface, served by app/Host.cpp (declared in app/Backend.hpp, which this unit of modules does not include).
namespace impactsim::app {
enum class Display : int { window, browser, none };
int serve(const std::string& port, Display display, const std::string& interfaceDirectory);
}

namespace {

template <typename Kind>
std::optional<Kind> parseKind(std::string_view text, int count) {
    for (int i = 0; i < count; ++i)
        if (name(static_cast<Kind>(i)) == text)
            return static_cast<Kind>(i);
    return std::nullopt;
}

int usage() {
    std::println("usage: impactsim [ui] [--browser | --serve] [--port <n>] [--ui <directory>]    the interface: in its window, in the browser, or only served");
    std::println("       impactsim model|run|render [options]");
    std::println("  --vehicle cityCar|sedan|suv|van");
    std::println("  --scenario fullWidthFrontal|offsetDeformable|smallOverlap|frontalPole|sidePole|obliqueWall|vehicleToVehicle");
    std::println("  --solver lumpedParameter|massSpring|finiteElement|positionBased");
    std::println("  --speed <km/h>  --overlap <0.1 to 1>  --mesh <metres>  --duration <seconds>");
    std::println("  --azimuth <degrees, -45 to 45>   the vehicle turned about the vertical, nose to the left when positive");
    std::println("  --elevation <degrees, -10 to 15> its nose lifted about the rear wheels, or dropped about the front ones");
    std::println("  --opponent cityCar|sedan|suv|van  --opponent-speed <km/h>   the other vehicle of vehicleToVehicle");
    std::println("  --opponent-azimuth <degrees>  --opponent-elevation <degrees>   its attitude");
    std::println("  --obj <file>    the mesh (model) or its last state (run) as Wavefront OBJ");
    std::println("  --csv <file>    time histories of a run");
    std::println("  --dummies <file>  positions of the bodies of the dummies, frame by frame, as CSV");
    std::println("  --injuries <file>  time histories measured on the dummies, as CSV");
    std::println("render: --png <file> [--time <s>] [--mode wireframe|hiddenLine|shaded|plasticStrain|stress|deformation|xray|realistic]");
    std::println("        [--width <px>] [--height <px>] [--yaw <deg>] [--pitch <deg>] [--distance <m>] [--no-obstacle]");
    std::println("        [--sequence <n>]   n pictures from the start to --time, numbered");
    std::println("  --unbelted  --no-airbag (frontal and side)  --no-side-airbag  --no-passenger");
    std::println("  --passenger [DUMMY]  --rear-left [DUMMY]  --rear-right [DUMMY]   seats taken; DUMMY is adult, child6 (on a booster) or child3 (in a child seat)");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string_view> arguments(argv + 1, argv + argc);
    if (arguments.empty() || arguments[0] == "ui" || arguments[0].starts_with("--")) {
        std::string port, directory;
        app::Display display = app::Display::window;
        for (std::size_t i = !arguments.empty() && arguments[0] == "ui" ? 1 : 0; i < arguments.size(); ++i) {
            if (arguments[i] == "--port" && i + 1 < arguments.size())
                port = arguments[++i];
            else if (arguments[i] == "--ui" && i + 1 < arguments.size())
                directory = arguments[++i];
            else if (arguments[i] == "--browser")
                display = app::Display::browser;
            else if (arguments[i] == "--serve" || arguments[i] == "--no-browser")
                display = app::Display::none;
            else
                return usage();
        }
        return app::serve(port, display, directory);
    }
    if ((arguments[0] != "model" && arguments[0] != "run" && arguments[0] != "render"))
        return usage();
    Scenario scenario = scenarioPreset(ScenarioKind::fullWidthFrontal);
    const std::array everySeat{&scenario.driver, &scenario.passenger, &scenario.rearLeft, &scenario.rearRight};
    std::string objPath, csvPath, dummyPath, injuryPath, pngPath;
    RenderOptions view;
    double viewTime = 0.06;
    int sequence = 1;
    std::optional<double> speed, duration, overlap, opponentSpeed;
    double azimuth = 0, elevation = 0, opponentAzimuth = 0, opponentElevation = 0;
    std::optional<VehicleKind> opponent;
    for (std::size_t i = 1; i < arguments.size(); ++i) {
        const auto value = [&]() -> std::string_view { return i + 1 < arguments.size() ? arguments[++i] : std::string_view{}; };
        if (arguments[i] == "--vehicle") {
            const auto kind = parseKind<VehicleKind>(value(), 4);
            if (!kind)
                return usage();
            scenario.vehicle = *kind;
        } else if (arguments[i] == "--scenario") {
            const auto kind = parseKind<ScenarioKind>(value(), scenarioKindCount);
            if (!kind)
                return usage();
            const VehicleKind vehicle = scenario.vehicle;
            const double meshSize = scenario.meshSize;
            const SolverKind solver = scenario.solver;
            scenario = scenarioPreset(*kind);
            scenario.vehicle = vehicle;
            scenario.meshSize = meshSize;
            scenario.solver = solver;
        } else if (arguments[i] == "--mesh") {
            scenario.meshSize = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--solver") {
            const auto kind = parseKind<SolverKind>(value(), 4);
            if (!kind)
                return usage();
            scenario.solver = *kind;
        } else if (arguments[i] == "--speed") {
            speed = kilometresPerHour(std::atof(std::string(value()).c_str()));
        } else if (arguments[i] == "--overlap") {
            overlap = std::clamp(std::atof(std::string(value()).c_str()), 0.1, 1.0);
        } else if (arguments[i] == "--opponent") {
            opponent = parseKind<VehicleKind>(value(), 4);
            if (!opponent)
                return usage();
        } else if (arguments[i] == "--azimuth" || arguments[i] == "--elevation" || arguments[i] == "--opponent-azimuth" || arguments[i] == "--opponent-elevation") {
            double& angle = arguments[i] == "--azimuth" ? azimuth : arguments[i] == "--elevation" ? elevation : arguments[i] == "--opponent-azimuth" ? opponentAzimuth : opponentElevation;
            const bool turn = arguments[i].ends_with("azimuth");
            angle = degrees(std::clamp(std::atof(std::string(value()).c_str()), turn ? -45.0 : -10.0, turn ? 45.0 : 15.0));
        } else if (arguments[i] == "--opponent-speed") {
            opponentSpeed = kilometresPerHour(std::atof(std::string(value()).c_str()));
        } else if (arguments[i] == "--duration") {
            duration = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--sequence") {
            sequence = std::clamp(std::atoi(std::string(value()).c_str()), 1, 600);
        } else if (arguments[i] == "--no-obstacle") {
            view.obstacle = false;
        } else if (arguments[i] == "--png") {
            pngPath = value();
        } else if (arguments[i] == "--time") {
            viewTime = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--mode") {
            const auto mode = parseKind<RenderMode>(value(), renderModeCount);
            if (!mode)
                return usage();
            view.mode = *mode;
        } else if (arguments[i] == "--width") {
            view.width = static_cast<std::uint32_t>(std::atoi(std::string(value()).c_str()));
        } else if (arguments[i] == "--height") {
            view.height = static_cast<std::uint32_t>(std::atoi(std::string(value()).c_str()));
        } else if (arguments[i] == "--yaw") {
            view.camera.yaw = degrees(std::atof(std::string(value()).c_str()));
        } else if (arguments[i] == "--pitch") {
            view.camera.pitch = degrees(std::atof(std::string(value()).c_str()));
        } else if (arguments[i] == "--distance") {
            view.camera.distance = std::atof(std::string(value()).c_str());
        } else if (arguments[i] == "--injuries") {
            injuryPath = value();
        } else if (arguments[i] == "--dummies") {
            dummyPath = value();
        } else if (arguments[i] == "--unbelted") {
            for (OccupantSetup* setup : everySeat)
                setup->belted = false;
        } else if (arguments[i] == "--no-side-airbag") {
            for (OccupantSetup* setup : everySeat)
                setup->sideAirbag = false;
        } else if (arguments[i] == "--no-airbag") {
            for (OccupantSetup* setup : everySeat)
                setup->airbag = setup->sideAirbag = false;
        } else if (arguments[i] == "--no-passenger") {
            scenario.passenger.present = false;
        } else if (arguments[i] == "--passenger" || arguments[i] == "--rear-left" || arguments[i] == "--rear-right") {
            // A seat is taken by an adult, unless the name of a child dummy follows.
            OccupantSetup& setup = arguments[i] == "--passenger" ? scenario.passenger : arguments[i] == "--rear-left" ? scenario.rearLeft : scenario.rearRight;
            setup.present = true;
            if (i + 1 < arguments.size() && !arguments[i + 1].starts_with("--")) {
                const auto dummy = parseKind<DummyKind>(arguments[++i], dummyKindCount);
                if (!dummy)
                    return usage();
                setup.dummy = *dummy;
            }
        } else if (arguments[i] == "--csv") {
            csvPath = value();
        } else if (arguments[i] == "--obj") {
            objPath = value();
        } else {
            return usage();
        }
    }
    if (speed)
        scenario.speed = *speed;
    if (duration)
        scenario.duration = *duration;
    if (overlap)
        scenario.overlap = *overlap;
    scenario.azimuth = azimuth;
    scenario.elevation = elevation;
    scenario.opponentAzimuth = opponentAzimuth;
    scenario.opponentElevation = opponentElevation;
    if (opponent)
        scenario.opponent = *opponent;
    if (opponentSpeed)
        scenario.opponentSpeed = *opponentSpeed;
    const auto save = [](const std::string& path, const std::string& text) {
        if (writeFile(path, std::span(reinterpret_cast<const std::uint8_t*>(text.data()), text.size())))
            return true;
        std::println(std::cerr, "cannot write {}", path);
        return false;
    };

    if (arguments[0] == "render") {
        if (pngPath.empty())
            return usage();
        auto renderer = Renderer::create();
        if (!renderer) {
            std::println(std::cerr, "cannot render: {}", renderer.error());
            return 1;
        }
        // One picture at the instant asked, or a sequence of them from the start to that instant.
        scenario.duration = std::clamp(viewTime, 0.0, scenario.duration);
        Simulation simulation(scenario);
        while (simulation.advance(0.5))
            ;
        const std::vector<Frame>& frames = simulation.frames();
        std::vector<Occupant> dummies;
        const auto setups = seating(scenario);
        for (std::size_t seat = 0; seat < setups.size(); ++seat)
            if (setups[seat].setup.present && seat < simulation.scene().vehicle.seats.size()) {
                dummies.emplace_back(simulation.scene(), seat, setups[seat].setup);
                dummies.back().follow(frames, simulation.glazing().broken);
                for (const GlassStrike& strike : dummies.back().strikes())
                    simulation.strike(strike.pane, strike.time, strike.where, strike.through);
            }
        const auto centreOf = [](const Frame& frame) {
            Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
            for (const Vec3f& p : frame.positions) {
                low = {std::min(low.x, double{p.x}), std::min(low.y, double{p.y}), std::min(low.z, double{p.z})};
                high = {std::max(high.x, double{p.x}), std::max(high.y, double{p.y}), std::max(high.z, double{p.z})};
            }
            return (low + high) * 0.5;
        };
        // A single picture aims at the vehicle as it is; a sequence keeps the camera still, between where the vehicle
        // starts and where it ends.
        view.camera.target = sequence > 1 ? (centreOf(frames.front()) + centreOf(frames.back())) * 0.5 : centreOf(frames.back());
        const std::filesystem::path path(pngPath);
        double spent = 0;
        Image image;
        for (int picture = 0; picture < std::max(sequence, 1); ++picture) {
            const std::size_t index = sequence > 1 ? (frames.size() - 1) * static_cast<std::size_t>(picture) / static_cast<std::size_t>(sequence - 1) : frames.size() - 1;
            std::vector<OccupantFrame> occupants;
            for (const Occupant& dummy : dummies)
                occupants.push_back(dummy.frames()[std::min(index, dummy.frames().size() - 1)]);
            const auto started = std::chrono::steady_clock::now();
            image = renderer->draw({&simulation.scene(), &frames[index], simulation.triangleFailure(), occupants, simulation.glazing().cracked, simulation.glazing().shards}, view);
            spent += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            std::filesystem::path target = path;
            if (sequence > 1)
                target.replace_filename(std::format("{}-{:03}{}", path.stem().string(), picture, path.extension().string()));
            const std::vector<std::uint8_t> bytes = target.extension() == ".jpg" ? encodeJpeg(image, 85) : encodePng(image);
            if (image.empty() || !writeFile(target, bytes)) {
                std::println(std::cerr, "cannot write {}", target.string());
                return 1;
            }
        }
        std::println("{} up to {:.0f} ms, {} view, {} x {}, {} picture(s) drawn in {:.0f} ms each on {}", name(scenario.kind), frames.back().time * 1000,
                     name(view.mode), image.width, image.height, std::max(sequence, 1), spent * 1000 / std::max(sequence, 1), renderer->device());
        return 0;
    }

    if (arguments[0] == "run") {
        Simulation simulation(scenario);
        const Mesh& mesh = simulation.scene().vehicle.mesh;
        std::println("{} / {} / {}: {} nodes, {} triangles, {:.1f} km/h", name(scenario.vehicle), name(scenario.kind), name(scenario.solver),
                     mesh.nodes.size(), mesh.triangles.size(), toKilometresPerHour(scenario.speed));
        while (simulation.advance(0.5))
            ;
        const Summary summary = simulation.summary();
        if (simulation.diverged())
            std::println("the computation became unstable and was stopped at {:.1f} ms", simulation.frames().back().time * 1000);
        std::println("time step {:.2f} us, {} steps, {:.1f} s of computation, {:.1f} % of the mass redistributed", summary.timeStep * 1e6,
                     summary.steps, summary.wallTime, summary.redistributedMass * 100);
        std::println("peak deceleration {:.1f} g (CFC 60), mean {:.1f} g, dynamic crush {:.0f} mm, zero velocity at {:.1f} ms",
                     summary.peakDeceleration, summary.meanDeceleration, summary.dynamicCrush * 1000, summary.timeOfZeroVelocity * 1000);
        std::println("velocity change {:.1f} km/h, rebound {:.1f} km/h, peak barrier force {:.0f} kN, energy balance within {:.1f} %",
                     toKilometresPerHour(summary.velocityChange), toKilometresPerHour(summary.reboundVelocity), summary.peakBarrierForce / 1000,
                     summary.energyError * 100);
        if (simulation.scene().opponent)
            std::println("opponent ({}, {:.0f} kg, {:.1f} km/h): velocity change {:.1f} km/h, peak deceleration {:.1f} g, crush {:.0f} mm; momentum within {:.2f} %",
                         simulation.scene().opponent->vehicle.spec.name, simulation.scene().opponent->vehicle.mesh.totalMass(),
                         toKilometresPerHour(scenario.opponentSpeed), toKilometresPerHour(summary.opponentVelocityChange), summary.opponentPeakDeceleration,
                         summary.opponentCrush * 1000, summary.momentumError * 100);
        std::vector<Occupant> occupants;
        const auto setups = seating(scenario);
        occupants.reserve(setups.size());
        for (std::size_t seat = 0; seat < setups.size(); ++seat)
            if (setups[seat].setup.present && seat < simulation.scene().vehicle.seats.size()) {
                Occupant& occupant = occupants.emplace_back(simulation.scene(), seat, setups[seat].setup);
                const OccupantSetup& fitted = occupant.setup();
                const DummyLimits limit = occupant.limits();
                occupant.follow(simulation.frames(), simulation.glazing().broken);
                for (const GlassStrike& strike : occupant.strikes()) {
                    simulation.strike(strike.pane, strike.time, strike.where, strike.through);
                    std::println("{}: {} the {} at {:.0f} ms", setups[seat].seat, strike.through ? "goes through" : "breaks",
                                 name(simulation.scene().vehicle.panes[strike.pane].kind), strike.time * 1000);
                }
                const Injuries injuries = occupant.injuries();
                const std::string_view dummy = fitted.dummy == DummyKind::adult ? "" : fitted.dummy == DummyKind::child6 ? "child of 6 on a booster, " : "child of 3 in a child seat, ";
                std::println("{} ({}{}{}): HIC15 {:.0f}, chest {:.1f} g over 3 ms, chest deflection {:.0f} mm, femurs {:.1f} / {:.1f} kN, Nij {:.2f}, belt {:.1f} kN",
                             setups[seat].seat, dummy, fitted.belted ? (fitted.dummy == DummyKind::child3 ? "harnessed" : "belted") : (fitted.dummy == DummyKind::child3 ? "unharnessed" : "unbelted"),
                             fitted.airbag ? ", airbag" : "", injuries.hic15, injuries.chestClip, injuries.chestDeflection * 1000, injuries.femurLeft / 1000, injuries.femurRight / 1000,
                             injuries.neckInjury, injuries.shoulderBeltPeak / 1000);
                std::println("  HIC window {:.1f} to {:.1f} ms, head peak {:.0f} g, restraints fired at {:.1f} ms, airbag up to {:.0f} kPa above the atmosphere",
                             injuries.hicStart * 1000, injuries.hicEnd * 1000, injuries.headPeak, occupant.fireTime() * 1000, injuries.airbagPeak / 1000);
                std::println("  risk: head {:.1f} %, chest {:.1f} %, neck {:.1f} %, femur {:.1f} %, combined {:.1f} %", injuries.headRisk * 100,
                             injuries.chestRisk * 100, injuries.neckRisk * 100, injuries.femurRisk * 100, injuries.combinedRisk * 100);
                if (fitted.dummy != DummyKind::adult)
                    std::println("  limits for this dummy: HIC15 {:.0f}, chest {:.0f} g, chest deflection {:.0f} mm, Nij {:.1f}", limit.hic15, limit.chestClip,
                                 limit.chestDeflection * 1000, limit.neckInjury);
                if (injuries.ejection > 0.005)
                    std::println("  ejection: up to {:.0f} % of the dummy outside the vehicle, {:.0f} % at the end ({})", injuries.ejection * 100,
                                 injuries.ejectionEnd * 100, injuries.ejection > 0.995 ? "complete" : "partial");
            }
        {
            // The glazing: what cracked, what shattered, and when.
            const Glazing& glazing = simulation.glazing();
            const std::size_t own = simulation.scene().vehicle.panes.size();
            std::string text;
            for (std::size_t p = 0; p < glazing.panes.size(); ++p) {
                if (glazing.broken[p] == std::numeric_limits<float>::infinity())
                    continue;
                const Pane& pane = glazing.panes[p];
                std::size_t cracked = 0;
                for (const std::uint32_t triangle : pane.triangles)
                    cracked += glazing.cracked[triangle] != std::numeric_limits<float>::infinity();
                text += std::format("{}{}{} {} at {:.0f} ms", text.empty() ? "" : "; ", p >= own ? "opponent " : "", name(pane.kind),
                                    pane.laminated ? std::format("cracked over {:.0f} %", 100.0 * static_cast<double>(cracked) / static_cast<double>(pane.triangles.size()))
                                                   : std::string("shattered"),
                                    glazing.broken[p] * 1000);
            }
            std::println("glazing: {}", text.empty() ? std::string("intact") : text + std::format("; {} shards", glazing.shards.size()));
        }

        if (!injuryPath.empty()) {
            std::string text = "time_s,occupant,head_g,chest_g,neck_axial_N,neck_moment_Nm,femur_left_N,femur_right_N,shoulder_belt_N,chest_deflection_m,airbag_gauge_Pa,outside\n";
            for (std::size_t o = 0; o < occupants.size(); ++o) {
                const InjuryChannels& c = occupants[o].channels();
                for (std::size_t i = 0; i < c.size(); ++i)
                    text += std::format("{:.4f},{},{:.2f},{:.2f},{:.0f},{:.1f},{:.0f},{:.0f},{:.0f},{:.4f},{:.0f},{:.3f}\n", static_cast<double>(i) * c.period, o,
                                        c.headAcceleration[i], c.chestAcceleration[i], c.neckAxialForce[i], c.neckMoment[i], c.femurLeft[i],
                                        c.femurRight[i], c.shoulderBeltForce[i], c.chestDeflection[i], c.airbagPressure[i], c.ejection[i]);
            }
            if (!save(injuryPath, text))
                return 1;
        }
        if (!dummyPath.empty()) {
            std::string text = "time_s,occupant,body,x_m,y_m,z_m\n";
            for (std::size_t o = 0; o < occupants.size(); ++o)
                for (std::size_t f = 0; f < occupants[o].frames().size(); ++f)
                    for (std::size_t b = 0; b < bodyCount; ++b) {
                        // In the frame of the passenger cell, where the motion of the dummy reads best.
                        const Pose& cabin = simulation.frames()[f].cabin;
                        const Vec3 p = cabin.rotation.inverseRotate(occupants[o].frames()[f].bodies[b].position - cabin.position);
                        text += std::format("{:.3f},{},{},{:.4f},{:.4f},{:.4f}\n", static_cast<double>(f) * Simulation::frameInterval, o,
                                            dummyShapes()[b].name, p.x, p.y, p.z);
                    }
            if (!save(dummyPath, text))
                return 1;
        }
        if (!csvPath.empty()) {
            const Channels& c = simulation.channels();
            const auto filtered = simulation.filteredAcceleration();
            std::string text = "time_s,velocity_m_s,acceleration_g,acceleration_cfc60_g,displacement_m,barrier_force_N,kinetic_J,internal_J,dissipated_J,total_J\n";
            for (std::size_t i = 0; i < c.size(); ++i)
                text += std::format("{:.5f},{:.4f},{:.3f},{:.3f},{:.5f},{:.1f},{:.1f},{:.1f},{:.1f},{:.1f}\n", static_cast<double>(i) * c.period, c.velocity[i],
                                    c.acceleration[i], filtered[i], c.displacement[i], c.barrierForce[i], c.kineticEnergy[i], c.internalEnergy[i],
                                    c.dissipatedEnergy[i], c.totalEnergy[i]);
            if (!save(csvPath, text))
                return 1;
        }
        if (!objPath.empty()) {
            std::vector<Vec3> last;
            for (const Vec3f& p : simulation.frames().back().positions)
                last.emplace_back(Vec3(p));
            if (!save(objPath, toWavefrontObj(mesh, last)))
                return 1;
        }
        return simulation.diverged() ? 1 : 0;
    }

    const Scene scene = buildScene(scenario);
    const Mesh& mesh = scene.vehicle.mesh;
    const auto [low, high] = mesh.bounds();
    std::println("{} / {}: {} nodes, {} triangles, {} links, {} parts, {:.0f} kg", name(scenario.vehicle), name(scenario.kind), mesh.nodes.size(),
                 mesh.triangles.size(), mesh.links.size(), mesh.parts.size(), mesh.totalMass());
    std::println("bounds: x [{:.2f}, {:.2f}]  y [{:.2f}, {:.2f}]  z [{:.2f}, {:.2f}]", low.x, high.x, low.y, high.y, low.z, high.z);
    if (!objPath.empty() && !save(objPath, toWavefrontObj(mesh)))
        return 1;
    return 0;
}
