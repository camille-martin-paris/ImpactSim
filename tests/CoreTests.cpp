// SPDX-License-Identifier: Apache-2.0
import std;
import impactsim.core;
import impactsim.testing;

using namespace impactsim;

namespace {

/// Decodes the stored deflate blocks of a PNG written by encodePng back to its RGB rows.
std::vector<std::uint8_t> storedRows(std::span<const std::uint8_t> png) {
    std::vector<std::uint8_t> rows;
    std::size_t at = 8;
    while (at + 12 <= png.size()) {
        const std::size_t size = (std::size_t{png[at]} << 24) | (std::size_t{png[at + 1]} << 16) | (std::size_t{png[at + 2]} << 8) | png[at + 3];
        if (std::string_view(reinterpret_cast<const char*>(png.data() + at + 4), 4) == "IDAT") {
            std::size_t p = at + 8 + 2;
            for (bool last = false; !last;) {
                last = png[p] == 1;
                const std::size_t count = png[p + 1] | (std::size_t{png[p + 2]} << 8);
                rows.insert(rows.end(), png.begin() + static_cast<std::ptrdiff_t>(p + 5), png.begin() + static_cast<std::ptrdiff_t>(p + 5 + count));
                p += 5 + count;
            }
        }
        at += 12 + size;
    }
    return rows;
}

}  // namespace

int main() {
    testing::Suite suite("core");

    suite.test("vectors and rotations", [&] {
        const Vec3 a{1, 2, 3}, b{-2, 0.5, 4};
        suite.near(dot(a, b), 11.0, 1e-12);
        suite.near(dot(cross(a, b), a), 0.0, 1e-12, "the cross product is normal to its first factor");
        const Quat q = Quat::fromAxisAngle({0, 0, 1}, pi / 2);
        const Vec3 r = q.rotate({1, 0, 0});
        suite.near(r.x, 0, 1e-12);
        suite.near(r.y, 1, 1e-12, "a quarter turn about Z takes X to Y");
        const Vec3 back = q.inverseRotate(r);
        suite.near(back.x, 1, 1e-12);
        const Vec3 viaMatrix = q.matrix() * Vec3{1, 0, 0};
        suite.near(length(viaMatrix - r), 0, 1e-12, "the matrix of a quaternion rotates as it does");
        const Vec3 rv = Quat::fromRotationVector({0.2, -0.4, 0.1}).rotationVector();
        suite.near(length(rv - Vec3{0.2, -0.4, 0.1}), 0, 1e-12, "rotation vector round trip");
    });

    suite.test("polar rotation of a deformed frame", [&] {
        const Quat expected = Quat::fromEuler(0.3, -0.2, 0.7);
        // A rotation followed by a stretch: the polar factor is the rotation.
        const Mat3 stretched = expected.matrix() * Mat3::diagonal({1.4, 0.8, 1.1});
        const Quat found = extractRotation(stretched, {}, 60);
        suite.near(length((found * expected.conjugate()).rotationVector()), 0, 1e-6);
    });

    suite.test("projection to Vulkan clip space", [&] {
        const Mat4f view = Mat4f::lookAt({0, -10, 0}, {0, 0, 0}, {0, 0, 1});
        const Mat4f projection = Mat4f::perspective(1.0f, 1.5f, 0.1f, 100.0f);
        const Vec3f centre = (projection * view).transformPoint({0, 0, 0});
        suite.near(centre.x, 0, 1e-5);
        suite.near(centre.y, 0, 1e-5);
        suite.within(centre.z, 0, 1, "depth of a visible point");
        const Vec3f above = (projection * view).transformPoint({0, 0, 1});
        suite.check(above.y < 0, "a point above the target is up on the screen, which is negative Y in Vulkan");
    });

    suite.test("CFC filter keeps a constant and removes a tone far above its class", [&] {
        const double period = 1e-4;
        std::vector<double> constant(2000, 3.5);
        const auto same = filterChannel(constant, period, ChannelClass::cfc60);
        suite.near(same[1000], 3.5, 1e-9);
        suite.near(same.front(), 3.5, 1e-9, "no transient at the start");
        std::vector<double> tone(4000);
        for (std::size_t i = 0; i < tone.size(); ++i)
            tone[i] = std::sin(2 * pi * 2000.0 * static_cast<double>(i) * period);
        const auto filtered = filterChannel(tone, period, ChannelClass::cfc60);
        const double residue = std::ranges::max(filtered | std::views::drop(500) | std::views::take(3000) | std::views::transform([](double v) { return std::abs(v); }));
        suite.check(residue < 0.01, "2 kHz is far above CFC 60");
        // The two passes together attenuate by 3 dB at 100 Hz, the corner of CFC 60.
        for (std::size_t i = 0; i < tone.size(); ++i)
            tone[i] = std::sin(2 * pi * 100.0 * static_cast<double>(i) * period);
        const auto corner = filterChannel(tone, period, ChannelClass::cfc60);
        const double amplitude = std::ranges::max(corner | std::views::drop(1000) | std::views::take(2000));
        suite.within(amplitude, 0.68, 0.74, "amplitude at the corner frequency");
    });

    suite.test("head injury criterion of a square pulse", [&] {
        // 60 g during 10 ms: HIC = 0.010 * 60^2.5.
        const double period = 1e-4;
        std::vector<double> pulse(1000, 0.0);
        for (std::size_t i = 300; i < 400; ++i)
            pulse[i] = 60.0;
        const HeadInjury hic = headInjuryCriterion(pulse, period, 0.015);
        suite.near(hic.value, 0.010 * std::pow(60.0, 2.5), 0.02 * 0.010 * std::pow(60.0, 2.5));
        suite.within(hic.start, 0.029, 0.031);
        suite.near(sustainedLevel(pulse, period, 0.003), 60.0, 1e-9, "sustained for 3 ms");
        std::vector<double> spike(1000, 10.0);
        for (std::size_t i = 300; i < 310; ++i)
            spike[i] = 90.0;
        suite.near(sustainedLevel(spike, period, 0.003), 10.0, 1e-9, "a spike of 1 ms does not count");
        suite.within(headInjuryRisk(700), 0.08, 0.20, "risk at the HIC15 limit of 700");
    });

    suite.test("PNG holds the pixels", [&] {
        Image image{3, 2, {}};
        for (std::uint8_t i = 0; i < 24; ++i)
            image.pixels.push_back(static_cast<std::uint8_t>(i * 10));
        const auto png = encodePng(image);
        suite.check(png.size() > 60 && png[1] == 'P' && png[2] == 'N' && png[3] == 'G');
        const auto rows = storedRows(png);
        suite.check(rows.size() == 2 * (1 + 3 * 3), "two rows of a filter byte and three RGB pixels");
        suite.check(rows.size() > 13 && rows[0] == 0 && rows[1] == 0 && rows[2] == 10 && rows[4] == 40 && rows[11] == 120 && rows[13] == 140);
    });

    suite.test("JPEG is a well-formed stream that grows with quality", [&] {
        Image image{67, 45, {}};
        Random random(7);
        for (std::uint32_t y = 0; y < image.height; ++y)
            for (std::uint32_t x = 0; x < image.width; ++x) {
                image.pixels.push_back(static_cast<std::uint8_t>(x * 3));
                image.pixels.push_back(static_cast<std::uint8_t>(y * 5));
                image.pixels.push_back(static_cast<std::uint8_t>(random.uniform(0, 255)));
                image.pixels.push_back(255);
            }
        const auto low = encodeJpeg(image, 30);
        const auto high = encodeJpeg(image, 95);
        suite.check(low.size() > 300 && low[0] == 0xFF && low[1] == 0xD8, "starts with SOI");
        suite.check(low[low.size() - 2] == 0xFF && low.back() == 0xD9, "ends with EOI");
        suite.check(high.size() > low.size(), "more quality, more bytes");
        suite.check(encodeJpeg(Image{}, 80).empty(), "no image, no file");
    });

    suite.test("colour scales run from cold to hot", [&] {
        const auto cold = sampleColorScale(ColorScale::rainbow, 0.0);
        const auto hot = sampleColorScale(ColorScale::rainbow, 1.0);
        suite.check(cold[2] > cold[0] && hot[0] > hot[2]);
        const auto beyond = sampleColorScale(ColorScale::viridis, 7.0);
        suite.near(beyond[0], 0.993, 1e-3, "values beyond the scale are clamped");
    });

    return suite.result();
}
