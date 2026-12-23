// SPDX-License-Identifier: Apache-2.0
// A test harness of a few lines: named cases, checks that report where they failed, a process status for CTest.
export module impactsim.testing;

import std;

export namespace impactsim::testing {

class Suite {
public:
    explicit Suite(std::string_view name) : suiteName(name) {}

    /// Runs one named case; an exception thrown by it fails the case.
    template <std::invocable Body>
    void test(std::string_view name, Body&& body) {
        current = name;
        const int before = failures;
        try {
            body();
        } catch (const std::exception& error) {
            fail(std::format("exception: {}", error.what()), std::source_location::current());
        }
        std::println("{} {} / {}", failures == before ? "[ ok ]" : "[FAIL]", suiteName, name);
    }

    void check(bool condition, std::string_view what = "condition", std::source_location where = std::source_location::current()) {
        ++checks;
        if (!condition)
            fail(what, where);
    }

    /// `value` within `tolerance` of `expected`, in absolute terms.
    void near(double value, double expected, double tolerance, std::string_view what = "value",
              std::source_location where = std::source_location::current()) {
        ++checks;
        if (!(std::abs(value - expected) <= tolerance))
            fail(std::format("{}: got {}, expected {} ± {}", what, value, expected, tolerance), where);
    }

    /// `value` in the closed interval [low, high].
    void within(double value, double low, double high, std::string_view what = "value",
                std::source_location where = std::source_location::current()) {
        ++checks;
        if (!(value >= low && value <= high))
            fail(std::format("{}: got {}, expected within [{}, {}]", what, value, low, high), where);
    }

    /// Prints the summary and returns the process status.
    [[nodiscard]] int result() const {
        std::println("{}: {} checks, {} failed", suiteName, checks, failures);
        return failures == 0 ? 0 : 1;
    }

private:
    void fail(std::string_view what, const std::source_location& where) {
        ++failures;
        std::println("  {}:{}: in \"{}\": {}", where.file_name(), where.line(), current, what);
    }

    std::string suiteName;
    std::string current;
    int checks = 0;
    int failures = 0;
};

}  // namespace impactsim::testing
