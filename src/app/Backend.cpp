// SPDX-License-Identifier: Apache-2.0
// The engine behind the interface: a simulation computed on its own thread and pictures drawn on another. This unit is not
// a module: it implements the plain header that the host of the interface includes.
#include "Backend.hpp"

import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.occupant;
import impactsim.render;

namespace impactsim::app {

namespace {

// ---------------------------------------------------------------------------------------------------------------- JSON

std::string number(double value) {
    if (!std::isfinite(value))
        return "0";
    return std::format("{:.6g}", value);
}
std::string jsonText(std::string_view text) {
    std::string result = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\')
            result += '\\';
        if (static_cast<unsigned char>(c) >= 0x20)
            result += c;
    }
    return result + '"';
}
/// At most `count` values of a series, evenly spaced, as a JSON array.
std::string series(std::span<const double> values, std::size_t count, double factor = 1.0) {
    std::string result = "[";
    const std::size_t step = std::max<std::size_t>(1, (values.size() + count - 1) / std::max<std::size_t>(count, 1));
    for (std::size_t i = 0; i < values.size(); i += step) {
        if (i > 0)
            result += ',';
        result += number(values[i] * factor);
    }
    return result + ']';
}
std::size_t seriesStep(std::size_t size, std::size_t count) {
    return std::max<std::size_t>(1, (size + count - 1) / std::max<std::size_t>(count, 1));
}

// ------------------------------------------------------------------------------------------------------ a simulation

struct OccupantResults {
    std::string seat;
    OccupantSetup setup;
    std::vector<OccupantFrame> frames;
    InjuryChannels channels;
    Injuries injuries;
    double fireTime = -1;
};

/// What a simulation has computed so far, as the other threads see it.
struct Published {
    std::vector<std::shared_ptr<const Frame>> frames;
    std::vector<float> triangleFailure, triangleCrack;
    std::shared_ptr<const std::vector<Shard>> shards;
    std::vector<std::pair<std::string, float>> glazing;  ///< the panes that broke: name and time
    Channels channels;
    std::vector<double> filtered;
    Summary summary;
    std::vector<OccupantResults> occupants;
    double progress = 0;
    bool finished = false, diverged = false;
    std::string error;
};

struct Run {
    Scenario scenario;
    std::uint32_t generation = 0;
    std::unique_ptr<Simulation> simulation;
    mutable std::mutex mutex;
    Published published;
    std::atomic<bool> cancelled = false;
    Vec3 centre;  ///< of the vehicle before the impact
    std::jthread worker;  // last: joined before what it uses is destroyed

    void compute() {
        try {
            std::vector<Occupant> occupants;
            std::vector<std::string> seats;
            const auto setups = seating(scenario);
            occupants.reserve(setups.size());
            for (std::size_t seat = 0; seat < setups.size(); ++seat)
                if (setups[seat].setup.present && seat < simulation->scene().vehicle.seats.size()) {
                    occupants.emplace_back(simulation->scene(), seat, setups[seat].setup);
                    seats.emplace_back(setups[seat].seat);
                }
            std::size_t copied = 0;
            bool more = true;
            while (more && !cancelled) {
                more = simulation->advance(0.03);
                const std::vector<Frame>& frames = simulation->frames();
                std::vector<std::size_t> known(occupants.size());
                for (std::size_t i = 0; i < occupants.size(); ++i)
                    known[i] = occupants[i].strikes().size();
                for (std::size_t i = 0; i < occupants.size(); ++i) {
                    occupants[i].follow(frames, simulation->glazing().broken);
                    // What a dummy broke of the glazing shows on the vehicle.
                    for (const GlassStrike& strike : occupants[i].strikes() | std::views::drop(known[i]))
                        simulation->strike(strike.pane, strike.time, strike.where, strike.through);
                }
                std::vector<std::shared_ptr<const Frame>> fresh;
                for (; copied < frames.size(); ++copied)
                    fresh.push_back(std::make_shared<const Frame>(frames[copied]));
                Published next;
                next.channels = simulation->channels();
                next.filtered = simulation->filteredAcceleration();
                next.summary = simulation->summary();
                next.triangleFailure.assign_range(simulation->triangleFailure());
                {
                    const Glazing& glazing = simulation->glazing();
                    next.triangleCrack = glazing.cracked;
                    next.shards = std::make_shared<const std::vector<Shard>>(glazing.shards);
                    const std::size_t own = simulation->scene().vehicle.panes.size();
                    for (std::size_t pane = 0; pane < glazing.panes.size(); ++pane)
                        if (glazing.broken[pane] != std::numeric_limits<float>::infinity())
                            next.glazing.emplace_back(std::format("{}{}", pane >= own ? "opponent." : "", name(glazing.panes[pane].kind)), glazing.broken[pane]);
                }
                next.progress = simulation->progress();
                next.finished = !more;
                next.diverged = simulation->diverged();
                for (std::size_t i = 0; i < occupants.size(); ++i)
                    next.occupants.push_back({seats[i], occupants[i].setup(), occupants[i].frames(), occupants[i].channels(), occupants[i].injuries(),
                                              occupants[i].fireTime()});
                const std::scoped_lock lock(mutex);
                next.frames = std::move(published.frames);
                next.frames.append_range(fresh);
                published = std::move(next);
            }
        } catch (const std::exception& failure) {
            const std::scoped_lock lock(mutex);
            published.finished = true;
            published.error = failure.what();
        }
    }
};

template <typename Kind>
Kind kindOf(double value, int count) {
    return static_cast<Kind>(std::clamp(static_cast<int>(std::lround(std::isfinite(value) ? value : 0.0)), 0, count - 1));
}
double bounded(double value, double low, double high, double otherwise) {
    return std::isfinite(value) ? std::clamp(value, low, high) : otherwise;
}

struct ViewRequest {
    RenderOptions options;
    Vec3 pan;
    double time = 0;
    int quality = 82;
    bool follow = false;
};

Frame between(const Frame& a, const Frame& b, double t) {
    Frame result = a;
    const auto ft = static_cast<float>(t);
    result.time = a.time + (b.time - a.time) * t;
    for (std::size_t i = 0; i < result.positions.size() && i < b.positions.size(); ++i)
        result.positions[i] = a.positions[i] + (b.positions[i] - a.positions[i]) * ft;
    const auto mix = [ft](std::vector<float>& target, const std::vector<float>& other) {
        for (std::size_t i = 0; i < target.size() && i < other.size(); ++i)
            target[i] += (other[i] - target[i]) * ft;
    };
    mix(result.plasticStrain, b.plasticStrain);
    mix(result.stress, b.stress);
    mix(result.barrierCrush, b.barrierCrush);
    result.cabin.position = a.cabin.position + (b.cabin.position - a.cabin.position) * t;
    result.cabin.rotation = nlerp(a.cabin.rotation, b.cabin.rotation, t);
    result.opponentCabin.position = a.opponentCabin.position + (b.opponentCabin.position - a.opponentCabin.position) * t;
    result.opponentCabin.rotation = nlerp(a.opponentCabin.rotation, b.opponentCabin.rotation, t);
    return result;
}

OccupantFrame between(const OccupantFrame& a, const OccupantFrame& b, double t) {
    OccupantFrame result = a;
    const auto ft = static_cast<float>(t);
    for (std::size_t i = 0; i < bodyCount; ++i) {
        result.bodies[i].position = a.bodies[i].position + (b.bodies[i].position - a.bodies[i].position) * t;
        result.bodies[i].rotation = nlerp(a.bodies[i].rotation, b.bodies[i].rotation, t);
    }
    for (std::size_t i = 0; i < result.shoulderBelt.size(); ++i)
        result.shoulderBelt[i] = a.shoulderBelt[i] + (b.shoulderBelt[i] - a.shoulderBelt[i]) * ft;
    for (std::size_t i = 0; i < result.lapBelt.size(); ++i)
        result.lapBelt[i] = a.lapBelt[i] + (b.lapBelt[i] - a.lapBelt[i]) * ft;
    result.airbagCentre = a.airbagCentre + (b.airbagCentre - a.airbagCentre) * ft;
    result.airbagRadius = a.airbagRadius + (b.airbagRadius - a.airbagRadius) * ft;
    return result;
}

}  // namespace

struct Backend::State {
    mutable std::mutex mutex;  ///< guards `current`, the queue and the pictures
    std::shared_ptr<Run> current;
    std::uint32_t generations = 0;

    std::condition_variable wake;
    std::deque<std::pair<std::uint64_t, ViewRequest>> queue;
    std::map<std::uint64_t, Picture> pictures;
    std::uint64_t tickets = 0;
    std::string rendererName, rendererError;
    std::jthread painter;  // last: joined before what it uses is destroyed

    std::shared_ptr<Run> run() const {
        const std::scoped_lock lock(mutex);
        return current;
    }

    void paint(const std::stop_token& stopping) {
        std::optional<Renderer> renderer;
        if (auto created = Renderer::create()) {
            renderer.emplace(std::move(*created));
            const std::scoped_lock lock(mutex);
            rendererName = renderer->device();
        } else {
            const std::scoped_lock lock(mutex);
            rendererError = created.error();
        }
        std::shared_ptr<Run> drawn;  // kept until another is drawn: the renderer knows a scene by its address
        for (;;) {
            std::uint64_t ticket = 0;
            ViewRequest request;
            std::shared_ptr<Run> subject;
            {
                std::unique_lock lock(mutex);
                wake.wait(lock, [&] { return stopping.stop_requested() || !queue.empty(); });
                if (stopping.stop_requested())
                    return;
                ticket = queue.front().first;
                request = queue.front().second;
                queue.pop_front();
                subject = current;
            }
            Picture picture;
            if (renderer && subject)
                picture = draw(*renderer, *subject, request);
            drawn = subject;
            const std::scoped_lock lock(mutex);
            pictures[ticket] = std::move(picture);
            // A picture nobody came for: its page is gone.
            while (pictures.size() > 8)
                pictures.erase(pictures.begin());
        }
    }

    static Picture draw(Renderer& renderer, const Run& subject, const ViewRequest& request) {
        std::shared_ptr<const Frame> before, after;
        std::vector<OccupantFrame> occupants;
        std::vector<float> failure, crack;
        std::shared_ptr<const std::vector<Shard>> shards;
        double fraction = 0;
        {
            const std::scoped_lock lock(subject.mutex);
            const Published& p = subject.published;
            if (p.frames.empty())
                return {};
            // Frames are recorded at regular instants.
            const double position = std::clamp(request.time / Simulation::frameInterval, 0.0, static_cast<double>(p.frames.size() - 1));
            const auto index = static_cast<std::size_t>(position);
            fraction = position - static_cast<double>(index);
            before = p.frames[index];
            after = index + 1 < p.frames.size() ? p.frames[index + 1] : before;
            for (const OccupantResults& occupant : p.occupants) {
                if (occupant.frames.empty())
                    continue;
                const std::size_t a = std::min(index, occupant.frames.size() - 1), b = std::min(index + 1, occupant.frames.size() - 1);
                occupants.push_back(a == b || fraction < 1e-6 ? occupant.frames[a] : between(occupant.frames[a], occupant.frames[b], fraction));
            }
            failure = p.triangleFailure;
            crack = p.triangleCrack;
            shards = p.shards;
        }
        std::optional<Frame> mixed;
        if (before != after && fraction > 1e-6)
            mixed = between(*before, *after, fraction);
        const Frame& frame = mixed ? *mixed : *before;

        RenderOptions options = request.options;
        options.camera.target = (request.follow ? frame.cabin.rotation.rotate(subject.centre) + frame.cabin.position : subject.centre) + request.pan;
        // Two vehicles take more room than one: the same setting of the camera shows them both.
        if (subject.simulation->scene().opponent)
            options.camera.distance *= 1.5;
        const Image image = renderer.draw({&subject.simulation->scene(), &frame, failure, occupants, crack, shards ? std::span<const Shard>(*shards) : std::span<const Shard>{}}, options);
        Picture picture;
        picture.width = image.width;
        picture.height = image.height;
        picture.time = frame.time;
        picture.fringeMaximum = fringeRange(options).first;
        if (!image.empty())
            picture.bytes = encodeJpeg(image, request.quality);
        return picture;
    }
};

Backend::Backend() : state(std::make_unique<State>()) {
    state->painter = std::jthread([s = state.get()](const std::stop_token& stopping) { s->paint(stopping); });
}

Backend::~Backend() {
    {
        const std::scoped_lock lock(state->mutex);
        if (state->current)
            state->current->cancelled = true;
    }
    state->painter.request_stop();
    state->wake.notify_all();
}

std::string Backend::catalogue() const {
    std::string json = "{\"scenarios\":[";
    for (int i = 0; i < scenarioKindCount; ++i) {
        const auto kind = static_cast<ScenarioKind>(i);
        const Scenario preset = scenarioPreset(kind);
        json += std::format("{}{{\"name\":{},\"speed\":{},\"overlap\":{},\"duration\":{},\"opponentSpeed\":{}}}", i ? "," : "", jsonText(name(kind)),
                            number(preset.speed * 3.6), number(preset.overlap), number(preset.duration), number(preset.opponentSpeed * 3.6));
    }
    json += "],\"vehicles\":[";
    for (int i = 0; i < 4; ++i) {
        const auto kind = static_cast<VehicleKind>(i);
        const VehicleSpec spec = vehicleSpec(kind);
        json += std::format("{}{{\"name\":{},\"length\":{},\"width\":{},\"height\":{},\"mass\":{}}}", i ? "," : "", jsonText(name(kind)), number(spec.length),
                            number(spec.width), number(spec.height), number(spec.mass));
    }
    json += "],\"solvers\":[";
    for (int i = 0; i < 4; ++i)
        json += std::format("{}{}", i ? "," : "", jsonText(name(static_cast<SolverKind>(i))));
    json += "],\"views\":[";
    for (int i = 0; i < renderModeCount; ++i)
        json += std::format("{}{}", i ? "," : "", jsonText(name(static_cast<RenderMode>(i))));
    json += "],\"scales\":[";
    for (int i = 0; i < 4; ++i) {
        json += std::format("{}[", i ? "," : "");
        for (int stop = 0; stop <= 10; ++stop) {
            const std::array<float, 3> c = sampleColorScale(static_cast<ColorScale>(i), stop / 10.0);
            json += std::format("{}[{},{},{}]", stop ? "," : "", std::lround(c[0] * 255), std::lround(c[1] * 255), std::lround(c[2] * 255));
        }
        json += ']';
    }
    json += "],\"dummies\":[";
    for (int i = 0; i < dummyKindCount; ++i)
        json += std::format("{}{}", i ? "," : "", jsonText(name(static_cast<DummyKind>(i))));
    json += std::format("],\"limits\":{{\"hic15\":{},\"chestClip\":{},\"chestDeflection\":{},\"femur\":{},\"neckInjury\":{}}}}}", number(InjuryLimits::hic15),
                        number(InjuryLimits::chestClip), number(InjuryLimits::chestDeflection * 1000), number(InjuryLimits::femur / 1000),
                        number(InjuryLimits::neckInjury));
    return json;
}

void Backend::run(const std::vector<double>& parameters) {
    const auto at = [&](std::size_t i, double otherwise) { return i < parameters.size() ? parameters[i] : otherwise; };
    Scenario scenario = scenarioPreset(kindOf<ScenarioKind>(at(0, 0), scenarioKindCount));
    scenario.vehicle = kindOf<VehicleKind>(at(1, 1), 4);
    scenario.solver = kindOf<SolverKind>(at(2, 2), 4);
    scenario.speed = kilometresPerHour(bounded(at(3, scenario.speed * 3.6), 5, 130, 50));
    scenario.overlap = bounded(at(4, scenario.overlap), 0.1, 1.0, scenario.overlap);
    scenario.duration = bounded(at(5, scenario.duration), 0.02, 0.3, scenario.duration);
    scenario.meshSize = bounded(at(6, 0.10), 0.06, 0.25, 0.10);
    scenario.driver = {.present = at(7, 1) > 0.5, .belted = at(8, 1) > 0.5, .airbag = at(9, 1) > 0.5, .sideAirbag = at(9, 1) > 0.5};
    scenario.passenger = {.present = at(10, 0) > 0.5, .belted = at(11, 1) > 0.5, .airbag = at(12, 1) > 0.5, .sideAirbag = at(12, 1) > 0.5,
                          .dummy = kindOf<DummyKind>(at(15, 0), dummyKindCount)};
    // The curtain over a rear window goes with the airbags of the seat in front of it.
    scenario.rearLeft = {.present = at(16, 0) > 0.5, .belted = at(17, 1) > 0.5, .airbag = false, .sideAirbag = at(9, 1) > 0.5,
                         .dummy = kindOf<DummyKind>(at(18, 1), dummyKindCount)};
    scenario.rearRight = {.present = at(19, 0) > 0.5, .belted = at(20, 1) > 0.5, .airbag = false, .sideAirbag = at(12, 1) > 0.5,
                          .dummy = kindOf<DummyKind>(at(21, 2), dummyKindCount)};

    // The attitude of each vehicle, in degrees.
    scenario.azimuth = degrees(bounded(at(22, 0), -45, 45, 0));
    scenario.elevation = degrees(bounded(at(23, 0), -10, 15, 0));
    scenario.opponentAzimuth = degrees(bounded(at(24, 0), -45, 45, 0));
    scenario.opponentElevation = degrees(bounded(at(25, 0), -10, 15, 0));
    scenario.opponent = kindOf<VehicleKind>(at(13, 1), 4);
    scenario.opponentSpeed = kilometresPerHour(bounded(at(14, scenario.opponentSpeed * 3.6), 0, 130, 50));

    auto next = std::make_shared<Run>();
    next->scenario = scenario;
    try {
        next->simulation = std::make_unique<Simulation>(scenario);
        Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
        for (const Vec3& p : next->simulation->scene().vehicle.mesh.nodes) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
        next->centre = (low + high) * 0.5;
    } catch (const std::exception& failure) {
        next->published.finished = true;
        next->published.error = failure.what();
    }
    std::shared_ptr<Run> previous;
    {
        const std::scoped_lock lock(state->mutex);
        next->generation = ++state->generations;
        previous = std::exchange(state->current, next);
    }
    if (previous)
        previous->cancelled = true;
    if (next->simulation)
        next->worker = std::jthread([run = next.get()] { run->compute(); });
}

std::string Backend::status() const {
    std::string renderer, rendererError;
    std::shared_ptr<Run> run;
    {
        const std::scoped_lock lock(state->mutex);
        run = state->current;
        renderer = state->rendererName;
        rendererError = state->rendererError;
    }
    std::string json = std::format("{{\"renderer\":{},\"rendererError\":{}", jsonText(renderer), jsonText(rendererError));
    if (run) {
        const std::scoped_lock lock(run->mutex);
        const Published& p = run->published;
        const Scenario& s = run->scenario;
        const Summary& m = p.summary;
        json += std::format(",\"generation\":{},\"state\":{},\"progress\":{},\"frames\":{},\"computed\":{},\"duration\":{},\"error\":{}", run->generation,
                            jsonText(!p.error.empty() ? "failed" : p.diverged ? "diverged" : p.finished ? "done" : "running"), number(p.progress),
                            p.frames.size(), number(p.frames.empty() ? 0.0 : p.frames.back()->time), number(s.duration), jsonText(p.error));
        json += std::format(",\"scenario\":[{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}]", static_cast<int>(s.kind), static_cast<int>(s.vehicle),
                            static_cast<int>(s.solver), number(s.speed * 3.6), number(s.overlap), number(s.duration), number(s.meshSize), s.driver.present ? 1 : 0,
                            s.driver.belted ? 1 : 0, s.driver.airbag ? 1 : 0, s.passenger.present ? 1 : 0, s.passenger.belted ? 1 : 0, s.passenger.airbag ? 1 : 0, static_cast<int>(s.opponent),
                            number(s.opponentSpeed * 3.6), static_cast<int>(s.passenger.dummy), s.rearLeft.present ? 1 : 0, s.rearLeft.belted ? 1 : 0,
                            static_cast<int>(s.rearLeft.dummy), s.rearRight.present ? 1 : 0, s.rearRight.belted ? 1 : 0, static_cast<int>(s.rearRight.dummy),
                            number(std::round(s.azimuth * 180 / pi)), number(std::round(s.elevation * 180 / pi)), number(std::round(s.opponentAzimuth * 180 / pi)),
                            number(std::round(s.opponentElevation * 180 / pi)));
        if (run->simulation) {
            const Mesh& mesh = run->simulation->scene().vehicle.mesh;
            json += std::format(",\"nodes\":{},\"triangles\":{},\"links\":{}", mesh.nodes.size(), mesh.triangles.size(), mesh.links.size());
        }
        json += ",\"glazing\":[";
        for (std::size_t i = 0; i < p.glazing.size(); ++i)
            json += std::format("{}[{},{}]", i ? "," : "", jsonText(p.glazing[i].first), number(p.glazing[i].second * 1000));
        json += "]";
        json += std::format(",\"summary\":{{\"initialEnergy\":{},\"peakDeceleration\":{},\"meanDeceleration\":{},\"dynamicCrush\":{},\"velocityChange\":{},"
                            "\"reboundVelocity\":{},\"timeOfZeroVelocity\":{},\"peakBarrierForce\":{},\"energyError\":{},\"redistributedMass\":{},\"timeStep\":{},"
                            "\"steps\":{},\"wallTime\":{},\"opponentVelocityChange\":{},\"opponentPeakDeceleration\":{},\"opponentCrush\":{},\"momentumError\":{}}}",
                            number(m.initialEnergy), number(m.peakDeceleration), number(m.meanDeceleration), number(m.dynamicCrush), number(m.velocityChange),
                            number(m.reboundVelocity), number(m.timeOfZeroVelocity), number(m.peakBarrierForce), number(m.energyError), number(m.redistributedMass),
                            number(m.timeStep), m.steps, number(m.wallTime), number(m.opponentVelocityChange), number(m.opponentPeakDeceleration), number(m.opponentCrush),
                            number(m.momentumError));
    }
    return json + '}';
}

std::string Backend::results() const {
    const std::shared_ptr<Run> run = state->run();
    if (!run)
        return "{}";
    const std::scoped_lock lock(run->mutex);
    const Published& p = run->published;
    constexpr std::size_t points = 480;
    const Channels& c = p.channels;
    std::string json = std::format("{{\"generation\":{},\"period\":{}", run->generation, number(c.period * static_cast<double>(seriesStep(c.size(), points))));
    json += ",\"velocity\":" + series(c.velocity, points, 3.6);
    json += ",\"acceleration\":" + series(std::span(p.filtered).first(std::min(p.filtered.size(), c.size())), points);
    json += ",\"displacement\":" + series(c.displacement, points, 1000);
    json += ",\"barrierForce\":" + series(c.barrierForce, points, 1e-3);
    json += ",\"kineticEnergy\":" + series(c.kineticEnergy, points, 1e-3);
    json += ",\"internalEnergy\":" + series(c.internalEnergy, points, 1e-3);
    json += ",\"dissipatedEnergy\":" + series(c.dissipatedEnergy, points, 1e-3);
    json += ",\"totalEnergy\":" + series(c.totalEnergy, points, 1e-3);
    if (!c.opponentVelocity.empty()) {
        json += ",\"opponentVelocity\":" + series(c.opponentVelocity, points, 3.6);
        json += ",\"opponentAcceleration\":" +
                series(c.opponentAcceleration.size() > 8 ? filterChannel(c.opponentAcceleration, c.period, ChannelClass::cfc60) : c.opponentAcceleration, points);
    }
    json += ",\"occupants\":[";
    for (std::size_t i = 0; i < p.occupants.size(); ++i) {
        const OccupantResults& o = p.occupants[i];
        const Injuries& j = o.injuries;
        const InjuryChannels& h = o.channels;
        // The interface shows the channels as a test report does: filtered.
        const auto filtered = [&](const std::vector<double>& channel, ChannelClass channelClass) {
            return channel.size() > 8 ? filterChannel(channel, h.period, channelClass) : channel;
        };
        json += std::format("{}{{\"seat\":{},\"belted\":{},\"hasAirbag\":{},\"fireTime\":{},\"period\":{}", i ? "," : "", jsonText(o.seat), o.setup.belted, o.setup.airbag,
                            number(o.fireTime), number(h.period * static_cast<double>(seriesStep(h.size(), points))));
        // The limits are those of the dummy in the seat; the standard sets none for the femurs of a child.
        const DummyLimits limit = injuryLimits(o.setup.dummy);
        json += std::format(",\"dummy\":{},\"limits\":{{\"hic15\":{},\"chestClip\":{},\"chestDeflection\":{},\"femur\":{},\"neckInjury\":{}}}", jsonText(name(o.setup.dummy)),
                            number(limit.hic15), number(limit.chestClip), number(limit.chestDeflection * 1000), number(limit.femur / 1000), number(limit.neckInjury));
        json += std::format(",\"injuries\":{{\"hic15\":{},\"hicStart\":{},\"hicEnd\":{},\"headPeak\":{},\"chestClip\":{},\"chestDeflection\":{},\"femurLeft\":{},"
                            "\"femurRight\":{},\"neckInjury\":{},\"neckTension\":{},\"shoulderBeltPeak\":{},\"headRisk\":{},\"chestRisk\":{},\"neckRisk\":{},"
                            "\"femurRisk\":{},\"combinedRisk\":{},\"airbagPeak\":{},\"ejection\":{},\"ejectionEnd\":{}}}",
                            number(j.hic15), number(j.hicStart), number(j.hicEnd), number(j.headPeak), number(j.chestClip), number(j.chestDeflection * 1000),
                            number(j.femurLeft / 1000), number(j.femurRight / 1000), number(j.neckInjury), number(j.neckTension / 1000),
                            number(j.shoulderBeltPeak / 1000), number(j.headRisk), number(j.chestRisk), number(j.neckRisk), number(j.femurRisk),
                            number(j.combinedRisk), number(j.airbagPeak / 1000), number(j.ejection), number(j.ejectionEnd));
        json += ",\"head\":" + series(filtered(h.headAcceleration, ChannelClass::cfc1000), points);
        json += ",\"chest\":" + series(filtered(h.chestAcceleration, ChannelClass::cfc180), points);
        json += ",\"belt\":" + series(filtered(h.shoulderBeltForce, ChannelClass::cfc60), points, 1e-3);
        json += ",\"femurLeft\":" + series(filtered(h.femurLeft, ChannelClass::cfc600), points, 1e-3);
        json += ",\"femurRight\":" + series(filtered(h.femurRight, ChannelClass::cfc600), points, 1e-3);
        json += ",\"deflection\":" + series(h.chestDeflection, points, 1000);
        json += ",\"airbag\":" + series(h.airbagPressure, points, 1e-3);
        json += ",\"ejection\":" + series(h.ejection, points, 100);
        json += '}';
    }
    return json + "]}";
}

std::uint64_t Backend::request(const std::vector<double>& view) {
    const auto at = [&](std::size_t i, double otherwise) { return i < view.size() && std::isfinite(view[i]) ? view[i] : otherwise; };
    ViewRequest request;
    RenderOptions& o = request.options;
    o.mode = kindOf<RenderMode>(at(0, 7), renderModeCount);
    o.camera.yaw = at(1, o.camera.yaw);
    o.camera.pitch = std::clamp(at(2, o.camera.pitch), -0.05, 1.55);
    o.camera.distance = std::clamp(at(3, o.camera.distance), 1.0, 60.0);
    request.pan = {std::clamp(at(4, 0), -20.0, 20.0), std::clamp(at(5, 0), -20.0, 20.0), std::clamp(at(6, 0), -2.0, 6.0)};
    o.width = static_cast<std::uint32_t>(std::clamp(at(7, 1280), 160.0, 2560.0));
    o.height = static_cast<std::uint32_t>(std::clamp(at(8, 720), 120.0, 1600.0));
    request.time = std::max(at(9, 0), 0.0);
    o.edges = at(10, 1) > 0.5;
    o.obstacle = at(11, 1) > 0.5;
    o.occupants = at(12, 1) > 0.5;
    o.floor = at(13, 1) > 0.5;
    o.shadows = at(14, 1) > 0.5;
    o.scale = kindOf<ColorScale>(at(15, 0), 4);
    o.bands = static_cast<int>(std::clamp(at(16, 12), 0.0, 32.0));
    o.fringeMaximum = std::max(at(17, 0), 0.0);
    request.quality = static_cast<int>(std::clamp(at(18, 82), 30.0, 95.0));
    request.follow = at(19, 0) > 0.5;
    o.camera.fieldOfView = std::clamp(at(20, o.camera.fieldOfView), 0.2, 1.4);

    std::uint64_t ticket = 0;
    {
        const std::scoped_lock lock(state->mutex);
        ticket = ++state->tickets;
        // The page asks for one picture at a time: an older request left in the queue is from a page that went away.
        while (state->queue.size() >= 4) {
            state->pictures[state->queue.front().first] = {};
            state->queue.pop_front();
        }
        state->queue.emplace_back(ticket, request);
    }
    state->wake.notify_one();
    return ticket;
}

std::optional<Picture> Backend::collect(std::uint64_t ticket) {
    const std::scoped_lock lock(state->mutex);
    const auto found = state->pictures.find(ticket);
    if (found == state->pictures.end())
        return ticket > state->tickets || ticket + 64 < state->tickets ? std::optional<Picture>{Picture{}} : std::nullopt;
    Picture picture = std::move(found->second);
    state->pictures.erase(found);
    return picture;
}

}  // namespace impactsim::app
