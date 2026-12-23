// SPDX-License-Identifier: Apache-2.0
// The host of the interface: the only unit that includes WebFront, compiled without the modules. It sees the engine through
// Backend.hpp.
#include "Backend.hpp"

#include <AppUI.hpp>
#include <webfront/WebFront.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <vector>

namespace impactsim::app {

namespace {

/// Opens the page in the browser of the system, unless the program was asked to only serve it.
struct Opener {
    static constexpr webfront::frontend::Action action = webfront::frontend::Action::keepServerRunning;
    static inline std::atomic<bool> opens = true;
    static void initialize() {}
    static void open(std::string_view, std::string_view) {}
    static void launch(std::string_view address, std::string_view port, std::string_view page) {
        if (opens)
            webfront::frontend::DefaultBrowserFrontend::launch(address, port, page);
    }
};

using App = webfront::BasicWF<webfront::NetProvider, webfront::fs::DocumentRootFirstFSWith<impactsim::ui::AppUI>, webfront::http::DefaultBuffersPolicy, Opener>;

/// Width, height, instant, top of the colour scale, JPEG.
using PictureReply = std::tuple<std::uint32_t, std::uint32_t, double, double, std::vector<std::uint8_t>>;

std::atomic<bool> interrupted = false;
extern "C" void onInterrupt(int) {
    interrupted = true;
}

}  // namespace

int serve(const std::string& port, bool openBrowser, const std::string& interfaceDirectory) {
    try {
        Backend backend;  // before the application: its callbacks use it
        // Something to look at while the first choices are made.
        backend.run({0, 1, 2, 50, 1, 0.14, 0.10, 1, 1, 1, 1, 1, 1});

        webfront::WebFrontConfig config;
        config.port = port;
        if (!interfaceDirectory.empty())
            config.documentRoot = interfaceDirectory;  // development: the files on disk are served in front of the embedded ones
        Opener::opens = openBrowser;
        App app{config};

        app.cppFunction("sim.catalogue", [&backend] { return backend.catalogue(); });
        app.cppFunction("sim.run", [&backend](std::vector<double> parameters) { backend.run(parameters); });
        app.cppFunction("sim.status", [&backend] { return backend.status(); });
        app.cppFunction("sim.results", [&backend] { return backend.results(); });
        app.cppFunction("view.render", [&app, &backend](std::vector<double> view) -> webfront::ResultTask<PictureReply> {
            const std::uint64_t ticket = backend.request(view);
            for (;;) {
                if (auto picture = backend.collect(ticket))
                    co_return PictureReply{picture->width, picture->height, picture->time, picture->fringeMaximum, std::move(picture->bytes)};
                co_await app.resumeAfter(std::chrono::milliseconds(1));
            }
        });

        std::signal(SIGINT, onInterrupt);
        std::signal(SIGTERM, onInterrupt);
        app.start();
        std::cout << "ImpactSim: http://127.0.0.1:" << app.port() << "/  (Ctrl+C to quit)" << std::endl;
        while (!interrupted)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        app.shutdown();
        return 0;
    } catch (const std::exception& failure) {
        std::cerr << "ImpactSim: the interface could not be served: " << failure.what() << '\n';
        return 1;
    }
}

}  // namespace impactsim::app
