// SPDX-License-Identifier: Apache-2.0
// The engine as the interface drives it: a test started and followed with plain values, pictures asked by ticket.
#include "../src/app/Backend.hpp"

import std;
import impactsim.testing;

using namespace impactsim;

int main() {
    testing::Suite suite("backend");
    app::Backend backend;
    const auto has = [](const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; };

    suite.test("the catalogue lists what the interface offers", [&] {
        const std::string catalogue = backend.catalogue();
        for (const std::string_view name : {"fullWidthFrontal", "sidePole", "vehicleToVehicle", "opponentSpeed", "cityCar", "van", "finiteElement", "positionBased", "wireframe", "realistic", "hic15"})
            suite.check(has(catalogue, name), std::string(name));
        suite.check(catalogue.front() == '{' && catalogue.back() == '}', "one JSON object");
    });

    suite.test("a test runs to its end and reports", [&] {
        // Offset barrier, city car, lumped parameters, 56 km/h, driver belted without airbag, passenger unbelted.
        backend.run({1, 0, 0, 56, 0.4, 0.12, 0.15, 1, 1, 0, 1, 0, 1});
        std::string status;
        for (int i = 0; i < 600 && !has(status = backend.status(), "\"state\":\"done\""); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        suite.check(has(status, "\"state\":\"done\""), "done");
        suite.check(has(status, "\"scenario\":[1,0,0,56,0.4,0.12,0.15,1,1,0,1,0,1,1,50,0,0,1,1,0,1,2,0,0,0,0]"), "the scenario asked: " + status.substr(0, 200));
        suite.check(has(status, "\"frames\":121"), "a frame every millisecond");
        const std::string results = backend.results();
        suite.check(has(results, "\"seat\":\"driver\"") && has(results, "\"seat\":\"passenger\""), "two dummies");
        suite.check(has(results, "\"belted\":false"), "the unbelted passenger");
        suite.check(!has(results, "nan") && !has(results, "inf"), "numbers only");
        suite.check(std::ranges::count(results, '[') == std::ranges::count(results, ']') && std::ranges::count(results, '{') == std::ranges::count(results, '}'),
                    "balanced JSON");
    });

    suite.test("two vehicles run against each other", [&] {
        // A city car at 50 km/h against a van at 40 km/h, lumped parameters, half an overlap, driver alone.
        backend.run({6, 0, 0, 50, 0.5, 0.10, 0.15, 1, 1, 1, 0, 1, 1, 3, 40});
        std::string status;
        for (int i = 0; i < 600 && !has(status = backend.status(), "\"state\":\"done\""); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        suite.check(has(status, "\"state\":\"done\""), "done");
        suite.check(has(status, "\"scenario\":[6,0,0,50,0.5,0.1,0.15,1,1,1,0,1,1,3,40,0,0,1,1,0,1,2,0,0,0,0]"), "the scenario asked: " + status.substr(0, 200));
        suite.check(has(status, "\"opponentVelocityChange\":") && !has(status, "\"opponentVelocityChange\":0,"), "the opponent is reported");
        const std::string results = backend.results();
        suite.check(has(results, "\"opponentVelocity\":[") && has(results, "\"opponentAcceleration\":["), "its channels too");
        suite.check(!has(results, "nan") && !has(results, "inf"), "numbers only");
    });

    suite.test("values out of range are brought back", [&] {
        backend.run({99, -4, 0, 1e9, std::numeric_limits<double>::quiet_NaN(), 50, 0.0001});
        const std::string status = backend.status();
        suite.check(has(status, "\"scenario\":[6,0,0,130,"), "kinds and speed are clamped: " + status.substr(0, 260));
        suite.check(has(status, ",0.3,0.06,"), "duration and mesh size are clamped");
    });

    suite.test("a picture is drawn for a ticket", [&] {
        if (has(backend.status(), "\"rendererError\":\"\"") == false) {
            std::println("backend: pictures skipped, no Vulkan here");
            return;
        }
        backend.run({0, 1, 0, 50, 1, 0.1, 0.15, 1, 1, 1, 0, 1, 1});
        std::optional<app::Picture> picture;
        // Until the first frame is computed, the answer is an empty picture; until the instant asked is, that of the last frame.
        for (int attempt = 0; attempt < 400 && (!picture || picture->bytes.empty() || picture->time < 0.0354 - 1e-6); ++attempt) {
            const std::uint64_t ticket = backend.request({2, 2.0, 0.3, 10, 0, 0, 0, 320, 200, 0.0354, 1, 1, 1, 1, 1, 0, 12, 0, 80, 0, 0.56});
            picture.reset();
            for (int i = 0; i < 2000 && !(picture = backend.collect(ticket)); ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            if (picture && (picture->bytes.empty() || picture->time < 0.0354 - 1e-6))
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (has(backend.status(), "\"renderer\":\"\"")) {
            std::println("backend: pictures skipped, no Vulkan here");
            return;
        }
        suite.check(picture && picture->width == 320 && picture->height == 200, "the size asked");
        suite.check(picture && picture->bytes.size() > 1000 && picture->bytes[0] == 0xFF && picture->bytes[1] == 0xD8, "a JPEG");
        suite.check(picture && picture->bytes.size() > 2 && picture->bytes[picture->bytes.size() - 2] == 0xFF && picture->bytes.back() == 0xD9, "ended as a JPEG");
        suite.check(picture && std::abs(picture->time - 0.0354) < 1e-6, "the instant asked, between two frames");
        const std::optional<app::Picture> unknown = backend.collect(backend.request({}) + 1000);
        suite.check(unknown && unknown->bytes.empty(), "an unknown ticket gets an empty picture");
    });

    return suite.result();
}
