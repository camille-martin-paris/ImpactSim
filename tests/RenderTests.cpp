// SPDX-License-Identifier: Apache-2.0
import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.occupant;
import impactsim.render;
import impactsim.testing;

using namespace impactsim;

int main() {
    testing::Suite suite("render");

    auto renderer = Renderer::create();
    if (!renderer) {
        // A machine without Vulkan cannot draw: that is reported, not failed. The CI of Linux installs a software driver.
        std::println("render: skipped, {}", renderer.error());
        return 0;
    }
    std::println("render: drawing on {}", renderer->device());

    Scenario scenario = scenarioPreset(ScenarioKind::offsetDeformable);
    scenario.solver = SolverKind::lumpedParameter;
    scenario.meshSize = 0.15;
    scenario.duration = 0.06;
    Simulation simulation(scenario);
    while (simulation.advance(10.0)) {
    }
    Occupant driver(simulation.scene(), 0, {});
    driver.follow(simulation.frames());
    const std::array occupants{driver.frames().back()};
    const RenderScene what{&simulation.scene(), &simulation.frames().back(), simulation.triangleFailure(), occupants};

    const auto statistics = [](const Image& image) {
        double sum = 0, squares = 0;
        for (std::size_t i = 0; i < image.pixels.size(); i += 4) {
            const double luminance = (image.pixels[i] + image.pixels[i + 1] + image.pixels[i + 2]) / 3.0;
            sum += luminance;
            squares += luminance * luminance;
        }
        const double count = static_cast<double>(image.pixels.size() / 4);
        const double mean = sum / count;
        return std::pair{mean, std::sqrt(std::max(0.0, squares / count - mean * mean))};
    };

    suite.test("every view draws an image of the size asked, with something in it", [&] {
        std::vector<Image> images;
        for (int mode = 0; mode < renderModeCount; ++mode) {
            RenderOptions options;
            options.mode = static_cast<RenderMode>(mode);
            options.width = 320;
            options.height = 200;
            options.camera.target = simulation.frames().back().cabin.position + Vec3{0, 0, 0.6};
            const Image image = renderer->draw(what, options);
            const std::string label{name(options.mode)};
            suite.check(image.width == 320 && image.height == 200 && image.pixels.size() == 320u * 200u * 4u, label + ": size");
            const auto [mean, deviation] = statistics(image);
            suite.check(deviation > 6.0, std::format("{}: contrast (deviation {:.1f})", label, deviation));
            suite.check(mean > 4.0 && mean < 250.0, std::format("{}: exposure (mean {:.1f})", label, mean));
            images.push_back(image);
        }
        for (std::size_t a = 0; a < images.size(); ++a)
            for (std::size_t b = a + 1; b < images.size(); ++b)
                suite.check(images[a].pixels != images[b].pixels, std::format("views {} and {} differ", a, b));
    });

    suite.test("two vehicles are drawn, without the plane where they meet", [&] {
        Scenario pair = scenarioPreset(ScenarioKind::vehicleToVehicle);
        pair.solver = SolverKind::lumpedParameter;
        pair.meshSize = 0.15;
        pair.duration = 0.06;
        Simulation both(pair);
        while (both.advance(10.0)) {
        }
        RenderOptions options;
        options.width = 320;
        options.height = 200;
        options.mode = RenderMode::shaded;
        options.camera.distance = 12;
        options.camera.target = {0, 0, 0.6};
        const RenderScene two{&both.scene(), &both.frames().back(), both.triangleFailure(), {}};
        const Image with = renderer->draw(two, options);
        options.obstacle = false;
        const Image without = renderer->draw(two, options);
        suite.check(with.pixels == without.pixels, "no obstacle is drawn between two vehicles");
        // Each vehicle covers its half of the picture: neither half is empty ground.
        const auto half = [&](std::uint32_t from, std::uint32_t to) {
            Image part;
            part.width = to - from;
            part.height = with.height;
            for (std::uint32_t y = 0; y < with.height; ++y)
                for (std::uint32_t x = from; x < to; ++x)
                    for (std::size_t c = 0; c < 4; ++c)
                        part.pixels.push_back(with.pixels[(std::size_t{y} * with.width + x) * 4 + c]);
            return statistics(part).second;
        };
        suite.check(half(0, 160) > 6.0 && half(160, 320) > 6.0, std::format("a vehicle on each side (deviations {:.1f} and {:.1f})", half(0, 160), half(160, 320)));
        for (const RenderMode mode : {RenderMode::deformation, RenderMode::xray, RenderMode::realistic}) {
            options.mode = mode;
            suite.check(statistics(renderer->draw(two, options)).second > 6.0, std::format("{}: contrast", name(mode)));
        }
    });

    suite.test("broken glass shows: crazed where it cracked, in shards where it shattered", [&] {
        Scenario side = scenarioPreset(ScenarioKind::sidePole);
        side.solver = SolverKind::massSpring;
        side.meshSize = 0.15;
        side.duration = 0.08;
        Simulation pole(side);
        while (pole.advance(10.0)) {
        }
        const Glazing& glazing = pole.glazing();
        suite.check(!glazing.shards.empty(), std::format("the impact left shards ({})", glazing.shards.size()));
        RenderOptions options;
        options.width = 320;
        options.height = 200;
        options.camera.yaw = 0.35;
        options.camera.distance = 6;
        options.camera.target = {0, 0, 0.8};
        for (const RenderMode mode : {RenderMode::realistic, RenderMode::shaded, RenderMode::hiddenLine}) {
            options.mode = mode;
            const RenderScene bare{&pole.scene(), &pole.frames().back(), pole.triangleFailure(), {}};
            const RenderScene broken{&pole.scene(), &pole.frames().back(), pole.triangleFailure(), {}, glazing.cracked, glazing.shards};
            const Image without = renderer->draw(bare, options), with = renderer->draw(broken, options);
            suite.check(!with.empty() && with.pixels != without.pixels, std::format("{}: the broken glass changes the picture", name(mode)));
        }
    });

    suite.test("the image follows the camera and the size", [&] {
        RenderOptions options;
        options.mode = RenderMode::shaded;
        options.width = 256;
        options.height = 144;
        const Image front = renderer->draw(what, options);
        options.camera.yaw += 1.5;
        const Image side = renderer->draw(what, options);
        suite.check(front.pixels != side.pixels, "another point of view");
        options.width = 400;
        options.height = 300;
        const Image larger = renderer->draw(what, options);
        suite.check(larger.width == 400 && larger.height == 300, "another size");
        const std::vector<std::uint8_t> png = encodePng(larger);
        suite.check(png.size() > 1000, "encodes to PNG");
    });

    return suite.result();
}
