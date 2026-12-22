// SPDX-License-Identifier: Apache-2.0
// Images leaving the program: PNG for pictures kept by the user, baseline JPEG for the frames sent to the page.
// Both encoders are written here so that the program depends on no image library.
export module impactsim.core:image;

import std;

export namespace impactsim {

/// An image of 8-bit RGBA pixels, rows from top to bottom.
struct Image {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> pixels;

    [[nodiscard]] bool empty() const { return width == 0 || height == 0 || pixels.size() < std::size_t{4} * width * height; }
};

/// PNG file of the image (RGB, opaque). The rows are stored without compression: quick to write, not small.
std::vector<std::uint8_t> encodePng(const Image& image);

/// Baseline JPEG file of the image, 4:4:4, `quality` from 1 to 100.
std::vector<std::uint8_t> encodeJpeg(const Image& image, int quality = 85);

/// Writes bytes to a file; false when the file could not be written.
bool writeFile(const std::filesystem::path& path, std::span<const std::uint8_t> bytes);

/// A colour scale of post-processing, sampled at `t` in [0, 1]: red, green, blue in [0, 1].
enum class ColorScale : int { rainbow = 0, viridis = 1, coolWarm = 2, inferno = 3 };
std::array<float, 3> sampleColorScale(ColorScale scale, double t);

}  // namespace impactsim
