// SPDX-License-Identifier: Apache-2.0
// The host of the interface: the only unit that includes WebFront, compiled without the modules. It sees the engine through
// Backend.hpp. The interface opens in a window of its own (WebView2, WKWebView or WebKitGTK) and, when asked or when no
// window can be opened, in the browser of the system.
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

template <typename Frontend>
using AppWith = webfront::BasicWF<webfront::NetProvider, webfront::fs::DocumentRootFirstFSWith<impactsim::ui::AppUI>, webfront::http::DefaultBuffersPolicy, Frontend>;

/// Width, height, instant, top of the colour scale, JPEG.
using PictureReply = std::tuple<std::uint32_t, std::uint32_t, double, double, std::vector<std::uint8_t>>;

std::atomic<bool> interrupted = false;
extern "C" void onInterrupt(int) {
    interrupted = true;
}

/// What the page calls.
template <typename App>
void install(App& app, Backend& backend) {
    app.onUIStarted([](typename App::UI) { std::cout << "ImpactSim: interface connected" << std::endl; });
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
}

/// The interface in the browser of the system, or only served: until the program is interrupted.
int serveInBrowser(Backend& backend, const webfront::WebFrontConfig& config, bool open) {
    Opener::opens = open;
    AppWith<Opener> app{config};
    install(app, backend);
    app.start();
    std::cout << "ImpactSim: http://127.0.0.1:" << app.port() << "/  (Ctrl+C to quit)" << std::endl;
    while (!interrupted)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    app.shutdown();
    return 0;
}

#if defined(WEBFRONT_NATIVE_WINDOW)
using Window = webfront::frontend::NativeOrBrowserFrontend;

/// The interface in a window of its own, until the window is closed. False when this session cannot open one.
bool serveInWindow(Backend& backend, const webfront::WebFrontConfig& config) {
    AppWith<Window> app{config};
    if (!Window::usesNativeWindow())
        return false;  // the frontend has said why on the error stream
    install(app, backend);
    // Ctrl+C in the terminal closes the window as its own button does.
    std::jthread watcher([&app](const std::stop_token& stopping) {
        while (!stopping.stop_requested() && !interrupted)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (interrupted)
            app.requestClose();
    });
    app.show();
    return true;
}
#endif

}  // namespace

int serve(const std::string& port, Display display, const std::string& interfaceDirectory) {
    try {
        Backend backend;  // before the application: its callbacks use it
        // Something to look at while the first choices are made.
        backend.run({0, 1, 2, 50, 1, 0.14, 0.10, 1, 1, 1, 1, 1, 1});

        webfront::WebFrontConfig config;
        config.port = port;
        if (!interfaceDirectory.empty())
            config.documentRoot = interfaceDirectory;  // development: the files on disk are served in front of the embedded ones
        config.window.title = "ImpactSim";
        config.window.width = 1440;
        config.window.height = 900;
        config.window.minimumWidth = 420;
        config.window.minimumHeight = 520;
        config.window.background = "#0a0d14";

        std::signal(SIGINT, onInterrupt);
        std::signal(SIGTERM, onInterrupt);
        if (display == Display::window) {
#if defined(WEBFRONT_NATIVE_WINDOW)
            if (serveInWindow(backend, config))
                return 0;
#else
            std::cerr << "ImpactSim: built without a native window engine, opening the browser of the system instead.\n";
#endif
            display = Display::browser;
        }
        return serveInBrowser(backend, config, display == Display::browser);
    } catch (const std::exception& failure) {
        std::cerr << "ImpactSim: the interface could not be served: " << failure.what() << '\n';
        return 1;
    }
}

}  // namespace impactsim::app
