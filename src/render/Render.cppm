// SPDX-License-Identifier: Apache-2.0
// Rendering with Vulkan, off screen: an image of the scene at one instant, for a page or a file. No window is opened, so
// the same code runs on a workstation, in a container with a software driver and on a machine without a display.
export module impactsim.render;

import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.occupant;

export namespace impactsim {

/// The views of a crash analysis, from the mesh to a photograph.
enum class RenderMode : int {
    wireframe,      ///< every edge of the mesh and every link
    hiddenLine,     ///< the mesh on white surfaces that hide what is behind
    shaded,         ///< flat shading, one colour for each part
    plasticStrain,  ///< fringe plot of the effective plastic strain
    stress,         ///< fringe plot of the von Mises stress
    deformation,    ///< fringe plot of the displacement relative to the passenger cell
    xray,           ///< a translucent body over the structure and the occupants
    realistic,      ///< paint, glass, rubber and asphalt under a sun that casts shadows
};
inline constexpr int renderModeCount = 8;
[[nodiscard]] std::string_view name(RenderMode mode);

/// A camera that orbits a target: yaw about the vertical from the X axis, pitch above the horizon.
struct Camera {
    Vec3 target{0, 0, 0.6};
    double yaw = 1.15;
    double pitch = 0.22;
    double distance = 9.0;
    double fieldOfView = 0.56;  ///< vertical, rad
};

struct RenderOptions {
    RenderMode mode = RenderMode::realistic;
    Camera camera;
    std::uint32_t width = 1280, height = 720;
    bool edges = true;      ///< outline the elements in the shaded and fringe views
    bool obstacle = true;
    bool occupants = true;
    bool floor = true;
    bool shadows = true;
    ColorScale scale = ColorScale::rainbow;
    int bands = 12;         ///< of the colour scale; 0 for a continuous one
    double fringeMaximum = 0;  ///< value at the top of the scale; 0 for the usual one of the mode
};

/// What to draw: a scene and one of its frames, with the dummies at the same instant.
struct RenderScene {
    const Scene* scene = nullptr;
    const Frame* frame = nullptr;
    std::span<const float> triangleFailure;
    std::span<const OccupantFrame> occupants;
    std::span<const float> triangleCrack{};  ///< when each triangle cracked, for laminated glass that stays in place
    std::span<const Shard> shards{};         ///< of the panes that shattered
};

/// The value at the top of the colour scale for a fringe mode, with its unit; {0, ""} for the other modes.
[[nodiscard]] std::pair<double, std::string_view> fringeRange(const RenderOptions& options);

class Renderer {
public:
    /// Loads Vulkan and picks a device. The error says what is missing.
    [[nodiscard]] static std::expected<Renderer, std::string> create();
    ~Renderer();
    Renderer(Renderer&&) noexcept;
    Renderer& operator=(Renderer&&) noexcept;

    [[nodiscard]] std::string_view device() const;
    /// An RGBA image of `what`, `options.width` by `options.height`.
    [[nodiscard]] Image draw(const RenderScene& what, const RenderOptions& options);

private:
    struct State;
    explicit Renderer(std::unique_ptr<State> state);
    std::unique_ptr<State> state;
};

}  // namespace impactsim
