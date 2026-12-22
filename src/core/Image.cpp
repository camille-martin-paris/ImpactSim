// SPDX-License-Identifier: Apache-2.0
module impactsim.core;

import std;

namespace impactsim {

namespace {

using Bytes = std::vector<std::uint8_t>;

// ---------------------------------------------------------------------------------------------------------------- PNG

constexpr std::array<std::uint32_t, 256> crcTable = [] {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t n = 0; n < 256; ++n) {
        std::uint32_t c = n;
        for (int k = 0; k < 8; ++k)
            c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        table[n] = c;
    }
    return table;
}();

std::uint32_t crc32(std::span<const std::uint8_t> data, std::uint32_t crc = 0xFFFFFFFFu) {
    for (const std::uint8_t byte : data)
        crc = crcTable[(crc ^ byte) & 0xFFu] ^ (crc >> 8);
    return crc;
}

void appendBigEndian(Bytes& out, std::uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8)
        out.push_back(static_cast<std::uint8_t>(value >> shift));
}

void appendChunk(Bytes& out, std::string_view type, std::span<const std::uint8_t> data) {
    appendBigEndian(out, static_cast<std::uint32_t>(data.size()));
    const std::size_t start = out.size();
    out.insert(out.end(), type.begin(), type.end());
    out.insert(out.end(), data.begin(), data.end());
    appendBigEndian(out, ~crc32(std::span(out).subspan(start)));
}

// --------------------------------------------------------------------------------------------------------------- JPEG

constexpr std::array<std::uint8_t, 64> zigZag{0,  1,  5,  6,  14, 15, 27, 28, 2,  4,  7,  13, 16, 26, 29, 42, 3,  8,  12, 17, 25, 30,
                                              41, 43, 9,  11, 18, 24, 31, 40, 44, 53, 10, 19, 23, 32, 39, 45, 52, 54, 20, 22, 33, 38,
                                              46, 51, 55, 60, 21, 34, 37, 47, 50, 56, 59, 61, 35, 36, 48, 49, 57, 58, 62, 63};

constexpr std::array<std::uint8_t, 64> luminanceQuantization{16, 11, 10, 16, 24,  40,  51,  61,  12, 12, 14, 19, 26,  58,  60,  55,
                                                             14, 13, 16, 24, 40,  57,  69,  56,  14, 17, 22, 29, 51,  87,  80,  62,
                                                             18, 22, 37, 56, 68,  109, 103, 77,  24, 35, 55, 64, 81,  104, 113, 92,
                                                             49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99};
constexpr std::array<std::uint8_t, 64> chrominanceQuantization{17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
                                                               24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
                                                               99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
                                                               99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99};

// The typical Huffman tables of ITU-T T.81, annex K: number of codes of each length (1 to 16), then the symbols.
constexpr std::array<std::uint8_t, 16> dcLuminanceCounts{0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
constexpr std::array<std::uint8_t, 16> dcChrominanceCounts{0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
constexpr std::array<std::uint8_t, 12> dcSymbols{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
constexpr std::array<std::uint8_t, 16> acLuminanceCounts{0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d};
constexpr std::array<std::uint8_t, 162> acLuminanceSymbols{
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81,
    0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18,
    0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75,
    0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99,
    0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5,
    0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};
constexpr std::array<std::uint8_t, 16> acChrominanceCounts{0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77};
constexpr std::array<std::uint8_t, 162> acChrominanceSymbols{
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32, 0x81, 0x08,
    0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25,
    0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47,
    0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74,
    0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97,
    0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba,
    0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe2, 0xe3, 0xe4,
    0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};

struct HuffmanCode {
    std::uint16_t bits = 0;
    std::uint8_t length = 0;
};
using HuffmanTable = std::array<HuffmanCode, 256>;

/// Canonical codes of a table given as counts per length and symbols in code order.
constexpr HuffmanTable buildHuffman(std::span<const std::uint8_t, 16> counts, std::span<const std::uint8_t> symbols) {
    HuffmanTable table{};
    std::uint16_t code = 0;
    std::size_t index = 0;
    for (std::size_t length = 1; length <= 16; ++length) {
        for (std::uint8_t i = 0; i < counts[length - 1]; ++i)
            table[symbols[index++]] = {code++, static_cast<std::uint8_t>(length)};
        code = static_cast<std::uint16_t>(code << 1);
    }
    return table;
}

constexpr HuffmanTable dcLuminanceTable = buildHuffman(dcLuminanceCounts, dcSymbols);
constexpr HuffmanTable dcChrominanceTable = buildHuffman(dcChrominanceCounts, dcSymbols);
constexpr HuffmanTable acLuminanceTable = buildHuffman(acLuminanceCounts, acLuminanceSymbols);
constexpr HuffmanTable acChrominanceTable = buildHuffman(acChrominanceCounts, acChrominanceSymbols);

class BitWriter {
public:
    explicit BitWriter(Bytes& output) : out(output) {}
    void write(std::uint32_t bits, int count) {
        accumulator = (accumulator << count) | (bits & ((1u << count) - 1u));
        filled += count;
        while (filled >= 8) {
            const auto byte = static_cast<std::uint8_t>(accumulator >> (filled - 8));
            out.push_back(byte);
            if (byte == 0xFF)
                out.push_back(0);
            filled -= 8;
        }
    }
    void write(HuffmanCode code) { write(code.bits, code.length); }
    void flush() {
        if (filled > 0)
            write(0x7F, 8 - filled);
    }

private:
    Bytes& out;
    std::uint64_t accumulator = 0;
    int filled = 0;
};

/// One-dimensional forward DCT of Arai, Agui and Nakajima over eight values `stride` apart; the outputs are scaled.
void forwardDct(float* d, std::size_t stride) {
    float& d0 = d[0];
    float& d1 = d[stride];
    float& d2 = d[2 * stride];
    float& d3 = d[3 * stride];
    float& d4 = d[4 * stride];
    float& d5 = d[5 * stride];
    float& d6 = d[6 * stride];
    float& d7 = d[7 * stride];
    const float tmp0 = d0 + d7, tmp7 = d0 - d7, tmp1 = d1 + d6, tmp6 = d1 - d6;
    const float tmp2 = d2 + d5, tmp5 = d2 - d5, tmp3 = d3 + d4, tmp4 = d3 - d4;
    float tmp10 = tmp0 + tmp3;
    const float tmp13 = tmp0 - tmp3;
    float tmp11 = tmp1 + tmp2;
    float tmp12 = tmp1 - tmp2;
    d0 = tmp10 + tmp11;
    d4 = tmp10 - tmp11;
    const float z1 = (tmp12 + tmp13) * 0.707106781f;
    d2 = tmp13 + z1;
    d6 = tmp13 - z1;
    tmp10 = tmp4 + tmp5;
    tmp11 = tmp5 + tmp6;
    tmp12 = tmp6 + tmp7;
    const float z5 = (tmp10 - tmp12) * 0.382683433f;
    const float z2 = tmp10 * 0.541196100f + z5;
    const float z4 = tmp12 * 1.306562965f + z5;
    const float z3 = tmp11 * 0.707106781f;
    const float z11 = tmp7 + z3, z13 = tmp7 - z3;
    d5 = z13 + z2;
    d3 = z13 - z2;
    d1 = z11 + z4;
    d7 = z11 - z4;
}

/// Number of bits of the magnitude of `value`, and the bits JPEG writes for it.
std::pair<int, std::uint32_t> magnitude(int value) {
    const int absolute = value < 0 ? -value : value;
    const int bits = absolute == 0 ? 0 : std::bit_width(static_cast<unsigned>(absolute));
    const int coded = value < 0 ? value - 1 : value;
    return {bits, static_cast<std::uint32_t>(coded) & ((1u << bits) - 1u)};
}

int encodeBlock(BitWriter& writer, std::array<float, 64>& block, const std::array<float, 64>& divisors, int previousDc,
                const HuffmanTable& dcTable, const HuffmanTable& acTable) {
    for (std::size_t row = 0; row < 8; ++row)
        forwardDct(block.data() + row * 8, 1);
    for (std::size_t column = 0; column < 8; ++column)
        forwardDct(block.data() + column, 8);
    std::array<int, 64> quantized{};
    for (std::size_t i = 0; i < 64; ++i)
        quantized[zigZag[i]] = static_cast<int>(std::lround(block[i] * divisors[i]));

    const int difference = quantized[0] - previousDc;
    const auto [dcBits, dcValue] = magnitude(difference);
    writer.write(dcTable[static_cast<std::size_t>(dcBits)]);
    if (dcBits > 0)
        writer.write(dcValue, dcBits);

    std::size_t last = 63;
    while (last > 0 && quantized[last] == 0)
        --last;
    for (std::size_t i = 1; i <= last; ++i) {
        std::size_t run = 0;
        while (quantized[i] == 0) {
            ++i;
            ++run;
        }
        while (run >= 16) {
            writer.write(acTable[0xF0]);
            run -= 16;
        }
        const auto [bits, value] = magnitude(quantized[i]);
        writer.write(acTable[(run << 4) | static_cast<std::size_t>(bits)]);
        writer.write(value, bits);
    }
    if (last != 63)
        writer.write(acTable[0x00]);
    return quantized[0];
}

void appendMarker(Bytes& out, std::uint8_t marker, std::span<const std::uint8_t> payload) {
    out.push_back(0xFF);
    out.push_back(marker);
    const auto size = static_cast<std::uint16_t>(payload.size() + 2);
    out.push_back(static_cast<std::uint8_t>(size >> 8));
    out.push_back(static_cast<std::uint8_t>(size & 0xFF));
    out.insert(out.end(), payload.begin(), payload.end());
}

void appendHuffmanTable(Bytes& out, std::uint8_t id, std::span<const std::uint8_t, 16> counts, std::span<const std::uint8_t> symbols) {
    Bytes payload{id};
    payload.insert(payload.end(), counts.begin(), counts.end());
    payload.insert(payload.end(), symbols.begin(), symbols.end());
    appendMarker(out, 0xC4, payload);
}

}  // namespace

std::vector<std::uint8_t> encodePng(const Image& image) {
    Bytes out{0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    if (image.empty())
        return {};
    Bytes header;
    appendBigEndian(header, image.width);
    appendBigEndian(header, image.height);
    header.insert(header.end(), {8, 2, 0, 0, 0});  // 8 bits, RGB, deflate, adaptive filtering, no interlace
    appendChunk(out, "IHDR", header);

    // The zlib stream: each row is a filter byte (none) and its RGB pixels, in stored deflate blocks.
    const std::size_t rowBytes = 1 + std::size_t{3} * image.width;
    Bytes raw;
    raw.reserve(rowBytes * image.height);
    for (std::uint32_t y = 0; y < image.height; ++y) {
        raw.push_back(0);
        const std::uint8_t* source = image.pixels.data() + std::size_t{4} * image.width * y;
        for (std::uint32_t x = 0; x < image.width; ++x, source += 4)
            raw.insert(raw.end(), {source[0], source[1], source[2]});
    }
    Bytes stream{0x78, 0x01};
    std::uint32_t a = 1, b = 0;
    for (std::size_t offset = 0; offset < raw.size();) {
        const std::size_t count = std::min<std::size_t>(65535, raw.size() - offset);
        const bool final = offset + count == raw.size();
        stream.push_back(final ? 1 : 0);
        stream.push_back(static_cast<std::uint8_t>(count & 0xFF));
        stream.push_back(static_cast<std::uint8_t>(count >> 8));
        stream.push_back(static_cast<std::uint8_t>(~count & 0xFF));
        stream.push_back(static_cast<std::uint8_t>((~count >> 8) & 0xFF));
        for (std::size_t i = 0; i < count; ++i) {
            a = (a + raw[offset + i]) % 65521u;
            b = (b + a) % 65521u;
        }
        stream.insert(stream.end(), raw.begin() + static_cast<std::ptrdiff_t>(offset), raw.begin() + static_cast<std::ptrdiff_t>(offset + count));
        offset += count;
    }
    appendBigEndian(stream, (b << 16) | a);
    appendChunk(out, "IDAT", stream);
    appendChunk(out, "IEND", {});
    return out;
}

std::vector<std::uint8_t> encodeJpeg(const Image& image, int quality) {
    if (image.empty() || image.width > 65535 || image.height > 65535)
        return {};
    quality = std::clamp(quality, 1, 100);
    const int scale = quality < 50 ? 5000 / quality : 200 - quality * 2;

    // Quantization tables in zigzag order, as the file stores them, and the divisors of the scaled DCT in natural order.
    constexpr std::array<float, 8> aanScale{1.0f * 2.828427125f, 1.387039845f * 2.828427125f, 1.306562965f * 2.828427125f, 1.175875602f * 2.828427125f,
                                            1.0f * 2.828427125f, 0.785694958f * 2.828427125f, 0.541196100f * 2.828427125f, 0.275899379f * 2.828427125f};
    std::array<std::uint8_t, 64> luminance{}, chrominance{};
    std::array<float, 64> luminanceDivisors{}, chrominanceDivisors{};
    for (std::size_t i = 0; i < 64; ++i) {
        luminance[zigZag[i]] = static_cast<std::uint8_t>(std::clamp((luminanceQuantization[i] * scale + 50) / 100, 1, 255));
        chrominance[zigZag[i]] = static_cast<std::uint8_t>(std::clamp((chrominanceQuantization[i] * scale + 50) / 100, 1, 255));
    }
    for (std::size_t row = 0, k = 0; row < 8; ++row)
        for (std::size_t column = 0; column < 8; ++column, ++k) {
            luminanceDivisors[k] = 1.0f / (static_cast<float>(luminance[zigZag[k]]) * aanScale[row] * aanScale[column]);
            chrominanceDivisors[k] = 1.0f / (static_cast<float>(chrominance[zigZag[k]]) * aanScale[row] * aanScale[column]);
        }

    Bytes out{0xFF, 0xD8};
    out.reserve(std::size_t{image.width} * image.height / 4 + 1024);
    appendMarker(out, 0xE0, std::array<std::uint8_t, 14>{'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0});
    Bytes tables{0};
    tables.insert(tables.end(), luminance.begin(), luminance.end());
    tables.push_back(1);
    tables.insert(tables.end(), chrominance.begin(), chrominance.end());
    appendMarker(out, 0xDB, tables);
    appendMarker(out, 0xC0,
                 std::array<std::uint8_t, 15>{8, static_cast<std::uint8_t>(image.height >> 8), static_cast<std::uint8_t>(image.height & 0xFF),
                                              static_cast<std::uint8_t>(image.width >> 8), static_cast<std::uint8_t>(image.width & 0xFF), 3,
                                              1, 0x11, 0, 2, 0x11, 1, 3, 0x11, 1});
    appendHuffmanTable(out, 0x00, dcLuminanceCounts, dcSymbols);
    appendHuffmanTable(out, 0x10, acLuminanceCounts, acLuminanceSymbols);
    appendHuffmanTable(out, 0x01, dcChrominanceCounts, dcSymbols);
    appendHuffmanTable(out, 0x11, acChrominanceCounts, acChrominanceSymbols);
    appendMarker(out, 0xDA, std::array<std::uint8_t, 10>{3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 0x3F, 0});

    BitWriter writer(out);
    int dcY = 0, dcU = 0, dcV = 0;
    std::array<float, 64> y{}, u{}, v{};
    for (std::uint32_t blockY = 0; blockY < image.height; blockY += 8) {
        for (std::uint32_t blockX = 0; blockX < image.width; blockX += 8) {
            for (std::uint32_t row = 0, k = 0; row < 8; ++row) {
                const std::uint32_t sourceY = std::min(blockY + row, image.height - 1);
                for (std::uint32_t column = 0; column < 8; ++column, ++k) {
                    const std::uint32_t sourceX = std::min(blockX + column, image.width - 1);
                    const std::uint8_t* pixel = image.pixels.data() + (std::size_t{sourceY} * image.width + sourceX) * 4;
                    const float r = pixel[0], g = pixel[1], b = pixel[2];
                    y[k] = 0.29900f * r + 0.58700f * g + 0.11400f * b - 128.0f;
                    u[k] = -0.16874f * r - 0.33126f * g + 0.50000f * b;
                    v[k] = 0.50000f * r - 0.41869f * g - 0.08131f * b;
                }
            }
            dcY = encodeBlock(writer, y, luminanceDivisors, dcY, dcLuminanceTable, acLuminanceTable);
            dcU = encodeBlock(writer, u, chrominanceDivisors, dcU, dcChrominanceTable, acChrominanceTable);
            dcV = encodeBlock(writer, v, chrominanceDivisors, dcV, dcChrominanceTable, acChrominanceTable);
        }
    }
    writer.flush();
    out.push_back(0xFF);
    out.push_back(0xD9);
    return out;
}

bool writeFile(const std::filesystem::path& path, std::span<const std::uint8_t> bytes) {
    std::ofstream file(path, std::ios::binary);
    if (!file)
        return false;
    file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    return file.good();
}

std::array<float, 3> sampleColorScale(ColorScale scale, double t) {
    struct Stop {
        float r, g, b;
    };
    // Control colours at equal intervals; the scales are those post-processors of crash codes offer.
    static constexpr std::array<Stop, 6> rainbow{{{0.05f, 0.10f, 0.85f}, {0.0f, 0.70f, 0.95f}, {0.10f, 0.80f, 0.25f}, {0.95f, 0.92f, 0.10f}, {0.98f, 0.52f, 0.05f}, {0.86f, 0.05f, 0.08f}}};
    static constexpr std::array<Stop, 6> viridis{{{0.267f, 0.005f, 0.329f}, {0.254f, 0.265f, 0.530f}, {0.164f, 0.471f, 0.558f}, {0.135f, 0.659f, 0.518f}, {0.478f, 0.821f, 0.318f}, {0.993f, 0.906f, 0.144f}}};
    static constexpr std::array<Stop, 6> coolWarm{{{0.230f, 0.299f, 0.754f}, {0.552f, 0.690f, 0.996f}, {0.800f, 0.850f, 0.930f}, {0.950f, 0.800f, 0.720f}, {0.958f, 0.603f, 0.482f}, {0.706f, 0.016f, 0.150f}}};
    static constexpr std::array<Stop, 6> inferno{{{0.001f, 0.000f, 0.014f}, {0.258f, 0.039f, 0.406f}, {0.578f, 0.148f, 0.404f}, {0.865f, 0.317f, 0.226f}, {0.988f, 0.645f, 0.040f}, {0.988f, 0.998f, 0.645f}}};
    const std::array<Stop, 6>& stops = scale == ColorScale::viridis ? viridis : scale == ColorScale::coolWarm ? coolWarm : scale == ColorScale::inferno ? inferno : rainbow;
    const double position = std::clamp(t, 0.0, 1.0) * static_cast<double>(stops.size() - 1);
    const std::size_t index = std::min(static_cast<std::size_t>(position), stops.size() - 2);
    const auto f = static_cast<float>(position - static_cast<double>(index));
    const Stop& a = stops[index];
    const Stop& b = stops[index + 1];
    return {a.r + (b.r - a.r) * f, a.g + (b.g - a.g) * f, a.b + (b.b - a.b) * f};
}

}  // namespace impactsim
