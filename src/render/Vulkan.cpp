// SPDX-License-Identifier: Apache-2.0
module;
#include <vulkan/vulkan_core.h>
#include "Library.hpp"
module impactsim.render;

import std;
import impactsim.core;
import impactsim.model;
import impactsim.physics;
import impactsim.occupant;

namespace impactsim {

namespace {

#include "Shaders.inc"

// The functions of Vulkan this renderer calls, looked up in the library of the system when the renderer is created.
#define IMPACTSIM_VULKAN(X)                                                                                                                         \
    X(EnumerateInstanceExtensionProperties) X(CreateInstance) X(DestroyInstance) X(EnumeratePhysicalDevices) X(GetPhysicalDeviceProperties)          \
    X(GetPhysicalDeviceQueueFamilyProperties) X(GetPhysicalDeviceMemoryProperties) X(GetPhysicalDeviceFormatProperties)                              \
    X(EnumerateDeviceExtensionProperties) X(CreateDevice) X(DestroyDevice) X(GetDeviceQueue) X(CreateCommandPool) X(DestroyCommandPool)              \
    X(AllocateCommandBuffers) X(CreateImage) X(DestroyImage) X(GetImageMemoryRequirements) X(AllocateMemory) X(FreeMemory) X(BindImageMemory)        \
    X(CreateImageView) X(DestroyImageView) X(CreateBuffer) X(DestroyBuffer) X(GetBufferMemoryRequirements) X(BindBufferMemory) X(MapMemory)          \
    X(CreateRenderPass) X(DestroyRenderPass) X(CreateFramebuffer) X(DestroyFramebuffer) X(CreateShaderModule) X(DestroyShaderModule)                 \
    X(CreatePipelineLayout) X(DestroyPipelineLayout) X(CreateGraphicsPipelines) X(DestroyPipeline) X(CreateDescriptorSetLayout)                      \
    X(DestroyDescriptorSetLayout) X(CreateDescriptorPool) X(DestroyDescriptorPool) X(AllocateDescriptorSets) X(UpdateDescriptorSets)                 \
    X(CreateSampler) X(DestroySampler) X(BeginCommandBuffer) X(EndCommandBuffer) X(ResetCommandBuffer) X(CmdBeginRenderPass) X(CmdEndRenderPass)     \
    X(CmdBindPipeline) X(CmdBindDescriptorSets) X(CmdBindVertexBuffers) X(CmdBindIndexBuffer) X(CmdDrawIndexed) X(CmdDraw) X(CmdSetViewport)         \
    X(CmdSetScissor) X(CmdPushConstants) X(CmdCopyImageToBuffer) X(CmdCopyBufferToImage) X(CmdPipelineBarrier) X(QueueSubmit) X(QueueWaitIdle)       \
    X(DeviceWaitIdle)

struct Api {
#define X(name) PFN_vk##name name = nullptr;
    IMPACTSIM_VULKAN(X)
#undef X
};

void* openLibrary() {
#if defined(_WIN32)
    return LoadLibraryA("vulkan-1.dll");
#else
#if defined(__APPLE__)
    constexpr std::array names{"libvulkan.1.dylib", "libvulkan.dylib", "/opt/homebrew/lib/libvulkan.1.dylib", "/usr/local/lib/libvulkan.1.dylib",
                               "libMoltenVK.dylib", "/opt/homebrew/lib/libMoltenVK.dylib", "/usr/local/lib/libMoltenVK.dylib"};
#else
    constexpr std::array names{"libvulkan.so.1", "libvulkan.so"};
#endif
    for (const char* name : names)
        if (void* library = dlopen(name, RTLD_NOW | RTLD_LOCAL))
            return library;
    return nullptr;
#endif
}

void* symbol(void* library, const char* name) {
#if defined(_WIN32)
    return GetProcAddress(library, name);
#else
    return dlsym(library, name);
#endif
}

/// A structure of Vulkan, zeroed, with its type set.
template <typename T>
T make(VkStructureType type) {
    T result{};
    result.sType = type;
    return result;
}

struct Vertex {
    float position[3];
    float normal[3];
    float reference[3];
    float scalar;
    std::uint8_t colour[4];
    float material;
};

// Materials, as the shaders number them.
enum Material : int { paint, metal, glass, rubber, plastic, ground, concrete, honeycomb, skin, joint, belt, fabric, steel, lamp, crazed, shard };

struct SceneUniforms {
    float viewProjection[16];
    float lightViewProjection[16];
    float camera[4];
    float light[4];
    float parameters[4];
    float backgroundTop[4];
    float backgroundBottom[4];
    float scale[16][4];
    float cameraRight[4];
    float cameraUp[4];
    float cameraForward[4];
};

struct DrawConstants {
    float tint[4];
    float flags[4];
};

struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkDeviceSize size = 0;
};

struct Texture {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
};

enum class Pass { opaque, transparent, lines };
struct Batch {
    Pass pass;
    std::uint32_t first, count;
    DrawConstants constants;
};

constexpr std::uint32_t shadowSize = 2048;
constexpr std::uint32_t textureSize = 256, textureLayers = 4;

/// The four textures of the realistic view, computed once: grain, tyre tread, asphalt, honeycomb.
std::vector<std::uint8_t> makeTextures() {
    std::vector<std::uint8_t> pixels(std::size_t{textureSize} * textureSize * 4 * textureLayers);
    Random random(20240607);
    // Tiling value noise: a lattice of random values, interpolated.
    const auto lattice = [&](std::uint32_t cells) {
        std::vector<float> values(std::size_t{cells} * cells);
        for (float& value : values)
            value = static_cast<float>(random.uniform());
        return [values = std::move(values), cells](double u, double v) {
            const double x = u * cells, y = v * cells;
            const auto x0 = static_cast<std::uint32_t>(x) % cells, y0 = static_cast<std::uint32_t>(y) % cells;
            const std::uint32_t x1 = (x0 + 1) % cells, y1 = (y0 + 1) % cells;
            const double fx = smoothstep(0.0, 1.0, x - std::floor(x)), fy = smoothstep(0.0, 1.0, y - std::floor(y));
            const double a = values[y0 * cells + x0], b = values[y0 * cells + x1], c = values[y1 * cells + x0], d = values[y1 * cells + x1];
            return a + (b - a) * fx + (c - a) * fy + (a - b - c + d) * fx * fy;
        };
    };
    const auto coarse = lattice(8), medium = lattice(32), fine = lattice(128), speckle = lattice(256);
    const auto byte = [](double value) { return static_cast<std::uint8_t>(std::clamp(value, 0.0, 1.0) * 255.0 + 0.5); };
    for (std::uint32_t y = 0; y < textureSize; ++y)
        for (std::uint32_t x = 0; x < textureSize; ++x) {
            const double u = (x + 0.5) / textureSize, v = (y + 0.5) / textureSize;
            const auto pixel = [&](std::uint32_t layer) { return pixels.data() + ((std::size_t{layer} * textureSize + y) * textureSize + x) * 4; };
            // Grain: metal flakes in red, a soft mottling in green, fine fibres in blue.
            std::uint8_t* p = pixel(0);
            p[0] = byte(speckle(u, v));
            p[1] = byte(0.5 * medium(u, v) + 0.5 * fine(u, v));
            p[2] = byte(0.3 * coarse(u, v) + 0.7 * fine(u, v));
            // Tread: grooves along the tyre and chevrons across it.
            p = pixel(1);
            const double along = std::abs(std::fmod(u * 4, 1.0) - 0.5), chevron = std::abs(std::fmod(v * 8 + std::abs(u * 4 - std::floor(u * 4) - 0.5), 1.0) - 0.5);
            p[0] = p[1] = p[2] = byte((along < 0.08 || chevron < 0.10 ? 0.15 : 0.75) + 0.25 * fine(u, v));
            // Asphalt: aggregate of several sizes.
            p = pixel(2);
            const double stones = speckle(u, v);
            p[0] = byte(0.25 * coarse(u, v) + 0.25 * medium(u, v) + 0.5 * stones * stones);
            p[1] = byte(0.5 * coarse(u, v) + 0.5 * fine(u, v));
            p[2] = byte(medium(u, v));
            // Honeycomb: the walls of hexagonal cells, bright on dark.
            p = pixel(3);
            const double sx = u * 6, sy = v * 6 / 0.8660254;
            const double row = std::floor(sy), column = std::floor(sx - 0.5 * std::fmod(row, 2.0));
            double nearest = 1e9, second = 1e9;
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc) {
                    const double r = row + dr, c = column + dc;
                    const double cx = c + 0.5 + 0.5 * std::fmod(std::abs(r), 2.0), cy = (r + 0.5) * 0.8660254;
                    const double d = std::hypot(sx - cx, sy * 0.8660254 - cy);
                    if (d < nearest) {
                        second = nearest;
                        nearest = d;
                    } else if (d < second) {
                        second = d;
                    }
                }
            p[0] = p[1] = p[2] = byte(second - nearest < 0.08 ? 1.0 : 0.12);
        }
    for (std::size_t i = 3; i < pixels.size(); i += 4)
        pixels[i] = 255;
    return pixels;
}

std::array<std::uint8_t, 4> rgba(const std::array<float, 3>& colour, float alpha = 1) {
    const auto byte = [](float value) { return static_cast<std::uint8_t>(std::clamp(value, 0.0f, 1.0f) * 255.0f + 0.5f); };
    return {byte(colour[0]), byte(colour[1]), byte(colour[2]), byte(alpha)};
}

}  // namespace

std::string_view name(RenderMode mode) {
    constexpr std::array<std::string_view, renderModeCount> names{"wireframe", "hiddenLine", "shaded", "plasticStrain",
                                                                   "stress",    "deformation", "xray",  "realistic"};
    return names[static_cast<std::size_t>(mode)];
}

std::pair<double, std::string_view> fringeRange(const RenderOptions& options) {
    const bool chosen = options.fringeMaximum > 0;
    switch (options.mode) {
    case RenderMode::plasticStrain: return {chosen ? options.fringeMaximum : 0.20, ""};
    case RenderMode::stress: return {chosen ? options.fringeMaximum : 600e6, "Pa"};
    case RenderMode::deformation: return {chosen ? options.fringeMaximum : 0.60, "m"};
    default: return {0.0, ""};
    }
}

struct Renderer::State {
    Api vk;
    VkInstance instance = VK_NULL_HANDLE;
    VkPhysicalDevice physical = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
    std::uint32_t queueFamily = 0;
    VkPhysicalDeviceMemoryProperties memory{};
    std::string deviceName;
    VkCommandPool pool = VK_NULL_HANDLE;
    VkCommandBuffer commands = VK_NULL_HANDLE;
    VkFormat depthFormat = VK_FORMAT_D32_SFLOAT;
    VkRenderPass shadowPass = VK_NULL_HANDLE, mainPass = VK_NULL_HANDLE;
    VkDescriptorSetLayout setLayout = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkDescriptorPool descriptors = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
    VkPipeline skyPipeline = VK_NULL_HANDLE, opaquePipeline = VK_NULL_HANDLE, transparentPipeline = VK_NULL_HANDLE, linePipeline = VK_NULL_HANDLE,
               shadowPipeline = VK_NULL_HANDLE;
    VkSampler shadowSampler = VK_NULL_HANDLE, textureSampler = VK_NULL_HANDLE;
    Texture shadowMap, textures, colourTarget, depthTarget, resolveTarget;
    VkFramebuffer shadowFramebuffer = VK_NULL_HANDLE, framebuffer = VK_NULL_HANDLE;
    std::uint32_t width = 0, height = 0;
    Buffer uniforms, vertexBuffer, indexBuffer, readback;

    // Geometry of the frame being drawn.
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<Batch> batches;
    std::uint32_t shadowCount = 0;

    // What does not change from one frame of a scene to the next.
    const Scene* prepared = nullptr;
    std::size_t preparedNodes = 0, preparedTriangles = 0;
    std::vector<std::uint32_t> vertexNode, vertexPart;
    std::vector<std::uint32_t> triangleVertices;
    std::vector<std::uint32_t> edgeVertices, linkVertices;
    std::vector<std::array<std::uint32_t, 2>> edgeTriangles;  ///< the triangles on each edge
    std::vector<Vec3f> sphere;
    std::vector<std::uint32_t> sphereIndices;

    ~State() { destroy(); }

    // ------------------------------------------------------------------------------------------------------- creation

    std::string create() {
        void* library = openLibrary();
        if (!library)
            return "the Vulkan library was not found on this system (libvulkan, vulkan-1.dll or MoltenVK)";
        const auto getInstanceProcAddr = reinterpret_cast<PFN_vkGetInstanceProcAddr>(symbol(library, "vkGetInstanceProcAddr"));
        if (!getInstanceProcAddr)
            return "the Vulkan library has no vkGetInstanceProcAddr";
        vk.EnumerateInstanceExtensionProperties =
            reinterpret_cast<PFN_vkEnumerateInstanceExtensionProperties>(getInstanceProcAddr(nullptr, "vkEnumerateInstanceExtensionProperties"));
        vk.CreateInstance = reinterpret_cast<PFN_vkCreateInstance>(getInstanceProcAddr(nullptr, "vkCreateInstance"));
        if (!vk.CreateInstance || !vk.EnumerateInstanceExtensionProperties)
            return "the Vulkan library cannot create an instance";

        // MoltenVK is a portability driver: the loader lists it only when asked to.
        std::uint32_t count = 0;
        vk.EnumerateInstanceExtensionProperties(nullptr, &count, nullptr);
        std::vector<VkExtensionProperties> available(count);
        vk.EnumerateInstanceExtensionProperties(nullptr, &count, available.data());
        std::vector<const char*> extensions;
        VkInstanceCreateFlags flags = 0;
        for (const VkExtensionProperties& extension : available)
            if (std::string_view(extension.extensionName) == "VK_KHR_portability_enumeration") {
                extensions.push_back("VK_KHR_portability_enumeration");
                flags |= 0x00000001;  // VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR
            }
        auto application = make<VkApplicationInfo>(VK_STRUCTURE_TYPE_APPLICATION_INFO);
        application.pApplicationName = "ImpactSim";
        application.apiVersion = VK_API_VERSION_1_1;
        auto instanceInfo = make<VkInstanceCreateInfo>(VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO);
        instanceInfo.flags = flags;
        instanceInfo.pApplicationInfo = &application;
        instanceInfo.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
        instanceInfo.ppEnabledExtensionNames = extensions.data();
        if (vk.CreateInstance(&instanceInfo, nullptr, &instance) != VK_SUCCESS)
            return "Vulkan could not create an instance (is a driver installed?)";
#define X(name)                                                                                    \
    if (!vk.name)                                                                                  \
        vk.name = reinterpret_cast<PFN_vk##name>(getInstanceProcAddr(instance, "vk" #name));        \
    if (!vk.name)                                                                                  \
        return "the Vulkan library lacks vk" #name;
        IMPACTSIM_VULKAN(X)
#undef X

        // A discrete card first, then an integrated one, a virtual one, and a software driver last.
        vk.EnumeratePhysicalDevices(instance, &count, nullptr);
        std::vector<VkPhysicalDevice> devices(count);
        vk.EnumeratePhysicalDevices(instance, &count, devices.data());
        int best = -1;
        for (const VkPhysicalDevice candidate : devices) {
            VkPhysicalDeviceProperties properties;
            vk.GetPhysicalDeviceProperties(candidate, &properties);
            std::uint32_t families = 0;
            vk.GetPhysicalDeviceQueueFamilyProperties(candidate, &families, nullptr);
            std::vector<VkQueueFamilyProperties> queues(families);
            vk.GetPhysicalDeviceQueueFamilyProperties(candidate, &families, queues.data());
            std::optional<std::uint32_t> graphics;
            for (std::uint32_t i = 0; i < families && !graphics; ++i)
                if (queues[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)
                    graphics = i;
            if (!graphics)
                continue;
            int score = 1;
            switch (properties.deviceType) {
            case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU: score = 4; break;
            case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU: score = 3; break;
            case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU: score = 2; break;
            default: break;
            }
            if (score > best) {
                best = score;
                physical = candidate;
                queueFamily = *graphics;
                deviceName = properties.deviceName;
            }
        }
        if (physical == VK_NULL_HANDLE)
            return "Vulkan found no device that can draw";
        vk.GetPhysicalDeviceMemoryProperties(physical, &memory);

        vk.EnumerateDeviceExtensionProperties(physical, nullptr, &count, nullptr);
        available.resize(count);
        vk.EnumerateDeviceExtensionProperties(physical, nullptr, &count, available.data());
        extensions.clear();
        for (const VkExtensionProperties& extension : available)
            if (std::string_view(extension.extensionName) == "VK_KHR_portability_subset")
                extensions.push_back("VK_KHR_portability_subset");
        const float priority = 1;
        auto queueInfo = make<VkDeviceQueueCreateInfo>(VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO);
        queueInfo.queueFamilyIndex = queueFamily;
        queueInfo.queueCount = 1;
        queueInfo.pQueuePriorities = &priority;
        auto deviceInfo = make<VkDeviceCreateInfo>(VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO);
        deviceInfo.queueCreateInfoCount = 1;
        deviceInfo.pQueueCreateInfos = &queueInfo;
        deviceInfo.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
        deviceInfo.ppEnabledExtensionNames = extensions.data();
        if (vk.CreateDevice(physical, &deviceInfo, nullptr, &device) != VK_SUCCESS)
            return "Vulkan could not open the device " + deviceName;
        vk.GetDeviceQueue(device, queueFamily, 0, &queue);

        auto poolInfo = make<VkCommandPoolCreateInfo>(VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO);
        poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        poolInfo.queueFamilyIndex = queueFamily;
        vk.CreateCommandPool(device, &poolInfo, nullptr, &pool);
        auto allocate = make<VkCommandBufferAllocateInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO);
        allocate.commandPool = pool;
        allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocate.commandBufferCount = 1;
        vk.AllocateCommandBuffers(device, &allocate, &commands);

        VkFormatProperties format;
        vk.GetPhysicalDeviceFormatProperties(physical, VK_FORMAT_D32_SFLOAT, &format);
        if (!(format.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT))
            depthFormat = VK_FORMAT_X8_D24_UNORM_PACK32;

        createPasses();
        createSamplersAndTextures();
        createDescriptors();
        if (!createPipelines())
            return "Vulkan could not build the pipelines on " + deviceName;
        uniforms = createBuffer(sizeof(SceneUniforms), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT);
        bindDescriptors();

        // A unit sphere, for the bodies of the dummies and the airbags.
        constexpr int rings = 10, sectors = 18;
        for (int r = 0; r <= rings; ++r)
            for (int s = 0; s <= sectors; ++s) {
                const double polar = pi * r / rings, azimuth = 2 * pi * s / sectors;
                sphere.emplace_back(Vec3f(Vec3{std::sin(polar) * std::cos(azimuth), std::sin(polar) * std::sin(azimuth), std::cos(polar)}));
            }
        for (std::uint32_t r = 0; r < rings; ++r)
            for (std::uint32_t s = 0; s < sectors; ++s) {
                const std::uint32_t a = r * (sectors + 1) + s, b = a + sectors + 1;
                for (const std::uint32_t i : {a, b, a + 1, a + 1, b, b + 1})
                    sphereIndices.push_back(i);
            }
        return {};
    }

    std::uint32_t memoryType(std::uint32_t bits, VkMemoryPropertyFlags wanted) const {
        for (std::uint32_t i = 0; i < memory.memoryTypeCount; ++i)
            if ((bits & (1u << i)) && (memory.memoryTypes[i].propertyFlags & wanted) == wanted)
                return i;
        return 0;
    }

    Buffer createBuffer(VkDeviceSize size, VkBufferUsageFlags usage) {
        Buffer result;
        result.size = size;
        auto info = make<VkBufferCreateInfo>(VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO);
        info.size = size;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        vk.CreateBuffer(device, &info, nullptr, &result.buffer);
        VkMemoryRequirements requirements;
        vk.GetBufferMemoryRequirements(device, result.buffer, &requirements);
        auto allocate = make<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        allocate.allocationSize = requirements.size;
        allocate.memoryTypeIndex = memoryType(requirements.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        vk.AllocateMemory(device, &allocate, nullptr, &result.memory);
        vk.BindBufferMemory(device, result.buffer, result.memory, 0);
        vk.MapMemory(device, result.memory, 0, VK_WHOLE_SIZE, 0, &result.mapped);
        return result;
    }
    void destroyBuffer(Buffer& buffer) {
        if (buffer.buffer != VK_NULL_HANDLE)
            vk.DestroyBuffer(device, buffer.buffer, nullptr);
        if (buffer.memory != VK_NULL_HANDLE)
            vk.FreeMemory(device, buffer.memory, nullptr);
        buffer = {};
    }
    /// A buffer of at least `size` bytes, kept from one frame to the next and grown when needed.
    void reserve(Buffer& buffer, VkDeviceSize size, VkBufferUsageFlags usage) {
        if (buffer.size >= size)
            return;
        destroyBuffer(buffer);
        buffer = createBuffer(size + size / 2, usage);
    }

    Texture createTexture(VkFormat format, std::uint32_t w, std::uint32_t h, VkSampleCountFlagBits samples, VkImageUsageFlags usage, VkImageAspectFlags aspect,
                          std::uint32_t layers = 1, std::uint32_t levels = 1) {
        Texture result;
        auto info = make<VkImageCreateInfo>(VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO);
        info.imageType = VK_IMAGE_TYPE_2D;
        info.format = format;
        info.extent = {w, h, 1};
        info.mipLevels = levels;
        info.arrayLayers = layers;
        info.samples = samples;
        info.tiling = VK_IMAGE_TILING_OPTIMAL;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        vk.CreateImage(device, &info, nullptr, &result.image);
        VkMemoryRequirements requirements;
        vk.GetImageMemoryRequirements(device, result.image, &requirements);
        auto allocate = make<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        allocate.allocationSize = requirements.size;
        allocate.memoryTypeIndex = memoryType(requirements.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        vk.AllocateMemory(device, &allocate, nullptr, &result.memory);
        vk.BindImageMemory(device, result.image, result.memory, 0);
        auto view = make<VkImageViewCreateInfo>(VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO);
        view.image = result.image;
        view.viewType = layers > 1 ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
        view.format = format;
        view.subresourceRange = {aspect, 0, levels, 0, layers};
        vk.CreateImageView(device, &view, nullptr, &result.view);
        return result;
    }
    void destroyTexture(Texture& texture) {
        if (texture.view != VK_NULL_HANDLE)
            vk.DestroyImageView(device, texture.view, nullptr);
        if (texture.image != VK_NULL_HANDLE)
            vk.DestroyImage(device, texture.image, nullptr);
        if (texture.memory != VK_NULL_HANDLE)
            vk.FreeMemory(device, texture.memory, nullptr);
        texture = {};
    }

    void createPasses() {
        {
            VkAttachmentDescription attachment{};
            attachment.format = depthFormat;
            attachment.samples = VK_SAMPLE_COUNT_1_BIT;
            attachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            attachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
            attachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
            attachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            attachment.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
            const VkAttachmentReference depthReference{0, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
            VkSubpassDescription subpass{};
            subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
            subpass.pDepthStencilAttachment = &depthReference;
            auto info = make<VkRenderPassCreateInfo>(VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO);
            info.attachmentCount = 1;
            info.pAttachments = &attachment;
            info.subpassCount = 1;
            info.pSubpasses = &subpass;
            vk.CreateRenderPass(device, &info, nullptr, &shadowPass);
        }
        {
            std::array<VkAttachmentDescription, 3> attachments{};
            attachments[0].format = VK_FORMAT_R8G8B8A8_UNORM;
            attachments[0].samples = VK_SAMPLE_COUNT_4_BIT;
            attachments[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            attachments[0].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
            attachments[0].finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            attachments[1].format = depthFormat;
            attachments[1].samples = VK_SAMPLE_COUNT_4_BIT;
            attachments[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            attachments[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
            attachments[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
            attachments[2].format = VK_FORMAT_R8G8B8A8_UNORM;
            attachments[2].samples = VK_SAMPLE_COUNT_1_BIT;
            attachments[2].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
            attachments[2].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            attachments[2].finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            for (VkAttachmentDescription& attachment : attachments) {
                attachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                attachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                attachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            }
            const VkAttachmentReference colourReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
            const VkAttachmentReference depthReference{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
            const VkAttachmentReference resolveReference{2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
            VkSubpassDescription subpass{};
            subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
            subpass.colorAttachmentCount = 1;
            subpass.pColorAttachments = &colourReference;
            subpass.pResolveAttachments = &resolveReference;
            subpass.pDepthStencilAttachment = &depthReference;
            // The shadow map written by the first pass is read by this one.
            VkSubpassDependency dependency{};
            dependency.srcSubpass = VK_SUBPASS_EXTERNAL;
            dependency.dstSubpass = 0;
            dependency.srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
            dependency.dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
            dependency.srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
            dependency.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
            auto info = make<VkRenderPassCreateInfo>(VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO);
            info.attachmentCount = static_cast<std::uint32_t>(attachments.size());
            info.pAttachments = attachments.data();
            info.subpassCount = 1;
            info.pSubpasses = &subpass;
            info.dependencyCount = 1;
            info.pDependencies = &dependency;
            vk.CreateRenderPass(device, &info, nullptr, &mainPass);
        }
    }

    void transition(VkImage image, VkImageLayout from, VkImageLayout to, std::uint32_t levels, std::uint32_t layers) {
        auto barrier = make<VkImageMemoryBarrier>(VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER);
        barrier.oldLayout = from;
        barrier.newLayout = to;
        barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = image;
        barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, levels, 0, layers};
        barrier.srcAccessMask = from == VK_IMAGE_LAYOUT_UNDEFINED ? 0 : VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = to == VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL ? VK_ACCESS_TRANSFER_WRITE_BIT : VK_ACCESS_SHADER_READ_BIT;
        vk.CmdPipelineBarrier(commands, from == VK_IMAGE_LAYOUT_UNDEFINED ? VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT : VK_PIPELINE_STAGE_TRANSFER_BIT,
                              to == VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL ? VK_PIPELINE_STAGE_TRANSFER_BIT : VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0,
                              nullptr, 0, nullptr, 1, &barrier);
    }

    void submit() {
        vk.EndCommandBuffer(commands);
        auto info = make<VkSubmitInfo>(VK_STRUCTURE_TYPE_SUBMIT_INFO);
        info.commandBufferCount = 1;
        info.pCommandBuffers = &commands;
        vk.QueueSubmit(queue, 1, &info, VK_NULL_HANDLE);
        vk.QueueWaitIdle(queue);
    }
    void begin() {
        vk.ResetCommandBuffer(commands, 0);
        auto info = make<VkCommandBufferBeginInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO);
        info.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vk.BeginCommandBuffer(commands, &info);
    }

    void createSamplersAndTextures() {
        shadowMap = createTexture(depthFormat, shadowSize, shadowSize, VK_SAMPLE_COUNT_1_BIT,
                                  VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, VK_IMAGE_ASPECT_DEPTH_BIT);
        auto framebufferInfo = make<VkFramebufferCreateInfo>(VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO);
        framebufferInfo.renderPass = shadowPass;
        framebufferInfo.attachmentCount = 1;
        framebufferInfo.pAttachments = &shadowMap.view;
        framebufferInfo.width = framebufferInfo.height = shadowSize;
        framebufferInfo.layers = 1;
        vk.CreateFramebuffer(device, &framebufferInfo, nullptr, &shadowFramebuffer);

        auto sampler = make<VkSamplerCreateInfo>(VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO);
        // Depth formats need not filter linearly: the shader averages nine comparisons itself.
        sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
        sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        sampler.addressModeU = sampler.addressModeV = sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sampler.compareEnable = VK_TRUE;
        sampler.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
        sampler.maxLod = 0;
        vk.CreateSampler(device, &sampler, nullptr, &shadowSampler);
        sampler.magFilter = sampler.minFilter = VK_FILTER_LINEAR;
        sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
        sampler.addressModeU = sampler.addressModeV = sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
        sampler.compareEnable = VK_FALSE;
        sampler.maxLod = 16;
        vk.CreateSampler(device, &sampler, nullptr, &textureSampler);

        // The textures and their smaller copies, each the average of four pixels of the one before.
        std::uint32_t levels = 1;
        while ((textureSize >> levels) > 0)
            ++levels;
        textures = createTexture(VK_FORMAT_R8G8B8A8_UNORM, textureSize, textureSize, VK_SAMPLE_COUNT_1_BIT,
                                 VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_IMAGE_ASPECT_COLOR_BIT, textureLayers, levels);
        std::vector<std::uint8_t> level = makeTextures();
        std::vector<std::uint8_t> all;
        std::vector<VkBufferImageCopy> regions;
        for (std::uint32_t mip = 0, size = textureSize; mip < levels; ++mip, size /= 2) {
            VkBufferImageCopy region{};
            region.bufferOffset = all.size();
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 0, textureLayers};
            region.imageExtent = {size, size, 1};
            regions.push_back(region);
            all.insert(all.end(), level.begin(), level.end());
            if (size == 1)
                break;
            const std::uint32_t half = size / 2;
            std::vector<std::uint8_t> next(std::size_t{half} * half * 4 * textureLayers);
            for (std::uint32_t layer = 0; layer < textureLayers; ++layer)
                for (std::uint32_t y = 0; y < half; ++y)
                    for (std::uint32_t x = 0; x < half; ++x)
                        for (std::uint32_t c = 0; c < 4; ++c) {
                            const auto at = [&](std::uint32_t px, std::uint32_t py) {
                                return std::uint32_t{level[((std::size_t{layer} * size + py) * size + px) * 4 + c]};
                            };
                            next[((std::size_t{layer} * half + y) * half + x) * 4 + c] =
                                static_cast<std::uint8_t>((at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) + at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1) + 2) / 4);
                        }
            level = std::move(next);
        }
        Buffer staging = createBuffer(all.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
        std::memcpy(staging.mapped, all.data(), all.size());
        begin();
        transition(textures.image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, levels, textureLayers);
        vk.CmdCopyBufferToImage(commands, staging.buffer, textures.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, static_cast<std::uint32_t>(regions.size()),
                                regions.data());
        transition(textures.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, levels, textureLayers);
        submit();
        destroyBuffer(staging);
    }

    void createDescriptors() {
        std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
        bindings[0] = {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
        bindings[1] = {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
        bindings[2] = {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
        auto layoutInfo = make<VkDescriptorSetLayoutCreateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO);
        layoutInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
        layoutInfo.pBindings = bindings.data();
        vk.CreateDescriptorSetLayout(device, &layoutInfo, nullptr, &setLayout);
        const VkPushConstantRange range{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(DrawConstants)};
        auto pipelineLayout = make<VkPipelineLayoutCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO);
        pipelineLayout.setLayoutCount = 1;
        pipelineLayout.pSetLayouts = &setLayout;
        pipelineLayout.pushConstantRangeCount = 1;
        pipelineLayout.pPushConstantRanges = &range;
        vk.CreatePipelineLayout(device, &pipelineLayout, nullptr, &layout);
        const std::array<VkDescriptorPoolSize, 2> sizes{{{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1}, {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2}}};
        auto poolInfo = make<VkDescriptorPoolCreateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO);
        poolInfo.maxSets = 1;
        poolInfo.poolSizeCount = static_cast<std::uint32_t>(sizes.size());
        poolInfo.pPoolSizes = sizes.data();
        vk.CreateDescriptorPool(device, &poolInfo, nullptr, &descriptors);
        auto allocate = make<VkDescriptorSetAllocateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO);
        allocate.descriptorPool = descriptors;
        allocate.descriptorSetCount = 1;
        allocate.pSetLayouts = &setLayout;
        vk.AllocateDescriptorSets(device, &allocate, &set);
    }

    void bindDescriptors() {
        const VkDescriptorBufferInfo buffer{uniforms.buffer, 0, sizeof(SceneUniforms)};
        const VkDescriptorImageInfo shadow{shadowSampler, shadowMap.view, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        const VkDescriptorImageInfo texture{textureSampler, textures.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        std::array<VkWriteDescriptorSet, 3> writes{};
        for (std::uint32_t i = 0; i < 3; ++i) {
            writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[i].dstSet = set;
            writes[i].dstBinding = i;
            writes[i].descriptorCount = 1;
            writes[i].descriptorType = i == 0 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        }
        writes[0].pBufferInfo = &buffer;
        writes[1].pImageInfo = &shadow;
        writes[2].pImageInfo = &texture;
        vk.UpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);
    }

    VkShaderModule shader(std::span<const std::uint32_t> code) {
        auto info = make<VkShaderModuleCreateInfo>(VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO);
        info.codeSize = code.size_bytes();
        info.pCode = code.data();
        VkShaderModule result = VK_NULL_HANDLE;
        vk.CreateShaderModule(device, &info, nullptr, &result);
        return result;
    }

    struct PipelineRecipe {
        std::span<const std::uint32_t> vertex, fragment;
        VkRenderPass pass;
        VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_4_BIT;
        VkPrimitiveTopology topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        bool vertexInput = true, depthTest = true, depthWrite = true, blend = false, depthBias = false, colour = true;
    };

    VkPipeline pipeline(const PipelineRecipe& recipe) {
        std::vector<VkPipelineShaderStageCreateInfo> stages;
        const VkShaderModule vertexModule = shader(recipe.vertex);
        const VkShaderModule fragmentModule = recipe.fragment.empty() ? VK_NULL_HANDLE : shader(recipe.fragment);
        auto stage = make<VkPipelineShaderStageCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO);
        stage.stage = VK_SHADER_STAGE_VERTEX_BIT;
        stage.module = vertexModule;
        stage.pName = "main";
        stages.push_back(stage);
        if (fragmentModule != VK_NULL_HANDLE) {
            stage.stage = VK_SHADER_STAGE_FRAGMENT_BIT;
            stage.module = fragmentModule;
            stages.push_back(stage);
        }
        const VkVertexInputBindingDescription binding{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX};
        const std::array<VkVertexInputAttributeDescription, 6> attributes{{
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, position)},
            {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, normal)},
            {2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, reference)},
            {3, 0, VK_FORMAT_R32_SFLOAT, offsetof(Vertex, scalar)},
            {4, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(Vertex, colour)},
            {5, 0, VK_FORMAT_R32_SFLOAT, offsetof(Vertex, material)},
        }};
        auto input = make<VkPipelineVertexInputStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO);
        if (recipe.vertexInput) {
            input.vertexBindingDescriptionCount = 1;
            input.pVertexBindingDescriptions = &binding;
            input.vertexAttributeDescriptionCount = static_cast<std::uint32_t>(attributes.size());
            input.pVertexAttributeDescriptions = attributes.data();
        }
        auto assembly = make<VkPipelineInputAssemblyStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO);
        assembly.topology = recipe.topology;
        auto viewport = make<VkPipelineViewportStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO);
        viewport.viewportCount = 1;
        viewport.scissorCount = 1;
        auto raster = make<VkPipelineRasterizationStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO);
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        raster.lineWidth = 1;
        raster.depthBiasEnable = recipe.depthBias ? VK_TRUE : VK_FALSE;
        raster.depthBiasConstantFactor = 2.0f;
        raster.depthBiasSlopeFactor = 2.5f;
        auto multisample = make<VkPipelineMultisampleStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO);
        multisample.rasterizationSamples = recipe.samples;
        auto depthState = make<VkPipelineDepthStencilStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO);
        depthState.depthTestEnable = recipe.depthTest ? VK_TRUE : VK_FALSE;
        depthState.depthWriteEnable = recipe.depthWrite ? VK_TRUE : VK_FALSE;
        depthState.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
        VkPipelineColorBlendAttachmentState attachment{};
        attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        attachment.blendEnable = recipe.blend ? VK_TRUE : VK_FALSE;
        attachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        attachment.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        attachment.colorBlendOp = VK_BLEND_OP_ADD;
        attachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
        attachment.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        attachment.alphaBlendOp = VK_BLEND_OP_ADD;
        auto blend = make<VkPipelineColorBlendStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO);
        blend.attachmentCount = recipe.colour ? 1 : 0;
        blend.pAttachments = &attachment;
        const std::array<VkDynamicState, 2> dynamics{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        auto dynamic = make<VkPipelineDynamicStateCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO);
        dynamic.dynamicStateCount = static_cast<std::uint32_t>(dynamics.size());
        dynamic.pDynamicStates = dynamics.data();
        auto info = make<VkGraphicsPipelineCreateInfo>(VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO);
        info.stageCount = static_cast<std::uint32_t>(stages.size());
        info.pStages = stages.data();
        info.pVertexInputState = &input;
        info.pInputAssemblyState = &assembly;
        info.pViewportState = &viewport;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &multisample;
        info.pDepthStencilState = &depthState;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamic;
        info.layout = layout;
        info.renderPass = recipe.pass;
        VkPipeline result = VK_NULL_HANDLE;
        vk.CreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &result);
        vk.DestroyShaderModule(device, vertexModule, nullptr);
        if (fragmentModule != VK_NULL_HANDLE)
            vk.DestroyShaderModule(device, fragmentModule, nullptr);
        return result;
    }

    bool createPipelines() {
        skyPipeline = pipeline({.vertex = sky_vert, .fragment = sky_frag, .pass = mainPass, .vertexInput = false, .depthTest = false, .depthWrite = false});
        opaquePipeline = pipeline({.vertex = mesh_vert, .fragment = mesh_frag, .pass = mainPass});
        transparentPipeline = pipeline({.vertex = mesh_vert, .fragment = mesh_frag, .pass = mainPass, .depthWrite = false, .blend = true});
        linePipeline = pipeline({.vertex = line_vert, .fragment = line_frag, .pass = mainPass, .topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST,
                                 .depthWrite = false, .blend = true});
        shadowPipeline = pipeline({.vertex = shadow_vert, .fragment = {}, .pass = shadowPass, .samples = VK_SAMPLE_COUNT_1_BIT, .depthBias = true,
                                   .colour = false});
        return skyPipeline && opaquePipeline && transparentPipeline && linePipeline && shadowPipeline;
    }

    void resize(std::uint32_t w, std::uint32_t h) {
        if (w == width && h == height)
            return;
        vk.DeviceWaitIdle(device);
        if (framebuffer != VK_NULL_HANDLE)
            vk.DestroyFramebuffer(device, framebuffer, nullptr);
        destroyTexture(colourTarget);
        destroyTexture(depthTarget);
        destroyTexture(resolveTarget);
        width = w;
        height = h;
        colourTarget = createTexture(VK_FORMAT_R8G8B8A8_UNORM, w, h, VK_SAMPLE_COUNT_4_BIT, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, VK_IMAGE_ASPECT_COLOR_BIT);
        depthTarget = createTexture(depthFormat, w, h, VK_SAMPLE_COUNT_4_BIT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_IMAGE_ASPECT_DEPTH_BIT);
        resolveTarget = createTexture(VK_FORMAT_R8G8B8A8_UNORM, w, h, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                                VK_IMAGE_ASPECT_COLOR_BIT);
        const std::array<VkImageView, 3> views{colourTarget.view, depthTarget.view, resolveTarget.view};
        auto info = make<VkFramebufferCreateInfo>(VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO);
        info.renderPass = mainPass;
        info.attachmentCount = static_cast<std::uint32_t>(views.size());
        info.pAttachments = views.data();
        info.width = w;
        info.height = h;
        info.layers = 1;
        vk.CreateFramebuffer(device, &info, nullptr, &framebuffer);
        reserve(readback, VkDeviceSize{4} * w * h, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    }

    void destroy() {
        if (device != VK_NULL_HANDLE) {
            vk.DeviceWaitIdle(device);
            for (const VkPipeline p : {skyPipeline, opaquePipeline, transparentPipeline, linePipeline, shadowPipeline})
                if (p != VK_NULL_HANDLE)
                    vk.DestroyPipeline(device, p, nullptr);
            for (const VkFramebuffer f : {framebuffer, shadowFramebuffer})
                if (f != VK_NULL_HANDLE)
                    vk.DestroyFramebuffer(device, f, nullptr);
            for (Texture* texture : {&shadowMap, &textures, &colourTarget, &depthTarget, &resolveTarget})
                destroyTexture(*texture);
            for (Buffer* buffer : {&uniforms, &vertexBuffer, &indexBuffer, &readback})
                destroyBuffer(*buffer);
            for (const VkSampler s : {shadowSampler, textureSampler})
                if (s != VK_NULL_HANDLE)
                    vk.DestroySampler(device, s, nullptr);
            if (descriptors != VK_NULL_HANDLE)
                vk.DestroyDescriptorPool(device, descriptors, nullptr);
            if (layout != VK_NULL_HANDLE)
                vk.DestroyPipelineLayout(device, layout, nullptr);
            if (setLayout != VK_NULL_HANDLE)
                vk.DestroyDescriptorSetLayout(device, setLayout, nullptr);
            for (const VkRenderPass p : {shadowPass, mainPass})
                if (p != VK_NULL_HANDLE)
                    vk.DestroyRenderPass(device, p, nullptr);
            if (pool != VK_NULL_HANDLE)
                vk.DestroyCommandPool(device, pool, nullptr);
            vk.DestroyDevice(device, nullptr);
            device = VK_NULL_HANDLE;
        }
        if (instance != VK_NULL_HANDLE) {
            vk.DestroyInstance(instance, nullptr);
            instance = VK_NULL_HANDLE;
        }
    }

    // ------------------------------------------------------------------------------------------------------- geometry

    static void put(float* target, const Vec3f& v) {
        target[0] = v.x;
        target[1] = v.y;
        target[2] = v.z;
    }
    std::uint32_t vertex(const Vec3f& position, const Vec3f& normal, const Vec3f& reference, const std::array<std::uint8_t, 4>& colour, int material,
                         float scalar = 0) {
        Vertex v{};
        put(v.position, position);
        put(v.normal, normal);
        put(v.reference, reference);
        v.scalar = scalar;
        std::ranges::copy(colour, v.colour);
        v.material = static_cast<float>(material);
        vertices.push_back(v);
        return static_cast<std::uint32_t>(vertices.size() - 1);
    }
    void quad(const Vec3f& a, const Vec3f& b, const Vec3f& c, const Vec3f& d, const std::array<std::uint8_t, 4>& colour, int material) {
        const Vec3f normal = normalized(cross(b - a, d - a), Vec3f{0, 0, 1});
        const std::uint32_t first = vertex(a, normal, a, colour, material);
        vertex(b, normal, b, colour, material);
        vertex(c, normal, c, colour, material);
        vertex(d, normal, d, colour, material);
        for (const std::uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u})
            indices.push_back(first + i);
    }
    void box(const Vec3& centre, const Vec3& half, double yaw, const std::array<std::uint8_t, 4>& colour, int material) {
        const Quat rotation = Quat::fromAxisAngle({0, 0, 1}, yaw);
        const auto corner = [&](double x, double y, double z) { return Vec3f(centre + rotation.rotate({x * half.x, y * half.y, z * half.z})); };
        quad(corner(-1, -1, -1), corner(-1, 1, -1), corner(-1, 1, 1), corner(-1, -1, 1), colour, material);
        quad(corner(1, -1, -1), corner(1, -1, 1), corner(1, 1, 1), corner(1, 1, -1), colour, material);
        quad(corner(-1, -1, -1), corner(-1, -1, 1), corner(1, -1, 1), corner(1, -1, -1), colour, material);
        quad(corner(-1, 1, -1), corner(1, 1, -1), corner(1, 1, 1), corner(-1, 1, 1), colour, material);
        quad(corner(-1, -1, 1), corner(-1, 1, 1), corner(1, 1, 1), corner(1, -1, 1), colour, material);
    }
    void ellipsoid(const Pose& pose, const Vec3& half, const std::array<std::uint8_t, 4>& colour, int material) {
        const auto first = static_cast<std::uint32_t>(vertices.size());
        for (const Vec3f& unit : sphere) {
            const Vec3 local{unit.x * half.x, unit.y * half.y, unit.z * half.z};
            const Vec3 normal = pose.rotation.rotate(normalized(Vec3{unit.x / half.x, unit.y / half.y, unit.z / half.z}));
            vertex(Vec3f(pose.position + pose.rotation.rotate(local)), Vec3f(normal), Vec3f(local), colour, material);
        }
        for (const std::uint32_t i : sphereIndices)
            indices.push_back(first + i);
    }

    void prepare(const Scene& scene) {
        const Mesh& mesh = scene.vehicle.mesh;
        if (prepared == &scene && preparedNodes == mesh.nodes.size() && preparedTriangles == mesh.triangles.size())
            return;
        prepared = &scene;
        preparedNodes = mesh.nodes.size();
        preparedTriangles = mesh.triangles.size();
        vertexNode.clear();
        vertexPart.clear();
        triangleVertices.clear();
        edgeVertices.clear();
        edgeTriangles.clear();
        linkVertices.clear();
        // A node shared by two parts is two vertices: each part has its colour and its normals.
        std::unordered_map<std::uint64_t, std::uint32_t> known;
        const auto vertexOf = [&](std::uint32_t node, std::uint32_t part) {
            const auto [it, added] = known.try_emplace(std::uint64_t{part} << 32 | node, static_cast<std::uint32_t>(vertexNode.size()));
            if (added) {
                vertexNode.push_back(node);
                vertexPart.push_back(part);
            }
            return it->second;
        };
        std::unordered_map<std::uint64_t, std::uint32_t> edges;
        for (std::uint32_t t = 0; t < mesh.triangles.size(); ++t) {
            const Triangle& triangle = mesh.triangles[t];
            std::array<std::uint32_t, 3> v{};
            for (std::size_t i = 0; i < 3; ++i)
                triangleVertices.push_back(v[i] = vertexOf(triangle.nodes[i], triangle.part));
            for (std::size_t i = 0; i < 3; ++i) {
                const std::uint32_t a = std::min(v[i], v[(i + 1) % 3]), b = std::max(v[i], v[(i + 1) % 3]);
                const auto [it, added] = edges.try_emplace(std::uint64_t{a} << 32 | b, static_cast<std::uint32_t>(edgeTriangles.size()));
                if (added) {
                    edgeVertices.push_back(a);
                    edgeVertices.push_back(b);
                    edgeTriangles.push_back({t, t});
                } else {
                    edgeTriangles[it->second][1] = t;
                }
            }
        }
        std::vector<std::uint32_t> anyVertex(mesh.nodes.size(), ~0u);
        for (std::uint32_t v = 0; v < vertexNode.size(); ++v)
            anyVertex[vertexNode[v]] = v;
        for (const Link& link : mesh.links)
            for (const std::uint32_t node : {link.a, link.b}) {
                if (anyVertex[node] == ~0u) {
                    anyVertex[node] = static_cast<std::uint32_t>(vertexNode.size());
                    vertexNode.push_back(node);
                    vertexPart.push_back(~0u);
                }
                linkVertices.push_back(anyVertex[node]);
            }
    }

    void build(const RenderScene& what, const RenderOptions& options) {
        const Scene& scene = *what.scene;
        const Frame& frame = *what.frame;
        const Mesh& mesh = scene.vehicle.mesh;
        const RenderMode mode = options.mode;
        vertices.clear();
        indices.clear();
        batches.clear();
        const DrawConstants plain{{1, 1, 1, 1}, {0, 0, 0, 0}};

        // The vehicle, and its opponent if it has one: each deforms relative to its own passenger cell.
        const double range = fringeRange(options).first;
        const std::uint32_t opponentFirst = scene.opponent ? scene.opponent->firstNode : ~0u;
        const auto cabinOf = [&](std::uint32_t node) -> const Pose& { return node >= opponentFirst ? frame.opponentCabin : frame.cabin; };
        const auto vehicleFirst = static_cast<std::uint32_t>(vertices.size());
        for (std::size_t v = 0; v < vertexNode.size(); ++v) {
            const std::uint32_t node = vertexNode[v];
            const Vec3f& position = frame.positions[node];
            float scalar = 0;
            if (mode == RenderMode::plasticStrain)
                scalar = static_cast<float>(frame.plasticStrain[node] / range);
            else if (mode == RenderMode::stress)
                scalar = static_cast<float>(frame.stress[node] / range);
            else if (mode == RenderMode::deformation)
                scalar = static_cast<float>(length(Vec3(position) - cabinOf(node).rotation.rotate(mesh.nodes[node]) - cabinOf(node).position) / range);
            int material = steel;
            std::array<std::uint8_t, 4> colour{90, 200, 255, 255};
            if (vertexPart[v] != ~0u) {
                const Part& part = mesh.parts[vertexPart[v]];
                colour = rgba(part.colour);
                switch (part.surface) {
                case Surface::paint: material = paint; break;
                case Surface::metal: material = metal; break;
                case Surface::glass: material = glass; break;
                case Surface::plastic: material = plastic; break;
                case Surface::rubber: material = rubber; break;
                case Surface::light: material = lamp; break;
                }
            }
            vertex(position, {}, Vec3f(mesh.nodes[node]), colour, material, scalar);
        }
        // Normals: each vertex takes the mean of its faces, weighted by their area.
        std::vector<Vec3f> normals(vertexNode.size());
        for (std::size_t t = 0; t < triangleVertices.size(); t += 3) {
            const std::uint32_t a = triangleVertices[t], b = triangleVertices[t + 1], c = triangleVertices[t + 2];
            const Vec3f n = cross(frame.positions[vertexNode[b]] - frame.positions[vertexNode[a]], frame.positions[vertexNode[c]] - frame.positions[vertexNode[a]]);
            normals[a] += n;
            normals[b] += n;
            normals[c] += n;
        }
        for (std::size_t v = 0; v < normals.size(); ++v)
            put(vertices[vehicleFirst + v].normal, normalized(normals[v], Vec3f{0, 0, 1}));

        // Glass goes with the transparent surfaces where a view shows it as glass; a broken pane is not drawn.
        const bool seeThrough = mode == RenderMode::realistic || mode == RenderMode::shaded;
        std::vector<std::uint32_t> transparent;
        const auto opaqueFirst = static_cast<std::uint32_t>(indices.size());
        for (std::size_t t = 0; t < triangleVertices.size(); t += 3) {
            const std::size_t triangle = t / 3;
            if (triangle < what.triangleFailure.size() && what.triangleFailure[triangle] <= static_cast<float>(frame.time))
                continue;
            const bool isGlass = mesh.parts[mesh.triangles[triangle].part].surface == Surface::glass;
            std::vector<std::uint32_t>& target = mode == RenderMode::xray || (seeThrough && isGlass) ? transparent : indices;
            if (seeThrough && isGlass && triangle < what.triangleCrack.size() && what.triangleCrack[triangle] <= static_cast<float>(frame.time)) {
                // Cracked laminated glass stays in its frame, crazed: its own vertices carry that look.
                for (std::size_t i = 0; i < 3; ++i) {
                    const Vertex& shared = vertices[vehicleFirst + triangleVertices[t + i]];
                    const std::array<std::uint8_t, 4> colour{shared.colour[0], shared.colour[1], shared.colour[2], shared.colour[3]};
                    target.push_back(vertex({shared.position[0], shared.position[1], shared.position[2]}, {shared.normal[0], shared.normal[1], shared.normal[2]},
                                            {shared.reference[0], shared.reference[1], shared.reference[2]}, colour, crazed));
                }
                continue;
            }
            for (std::size_t i = 0; i < 3; ++i)
                target.push_back(vehicleFirst + triangleVertices[t + i]);
        }
        // The shards of the panes that shattered, each a small triangle that tumbles as it falls.
        if (mode != RenderMode::wireframe && mode != RenderMode::xray)
            for (const Shard& piece : what.shards) {
                if (piece.time > static_cast<float>(frame.time))
                    continue;
                const Vec3f centre = piece.at(frame.time);
                const auto turn = [&](std::uint32_t salt) {
                    const std::uint32_t h = (piece.seed + salt) * 2654435761u;
                    return static_cast<float>(h >> 8) / 16777216.0f;
                };
                // It stops turning once it lies on the ground.
                const float flight = centre.z > 0.0045f ? static_cast<float>(frame.time) - piece.time : 0.0f;
                const float angle = 6.2832f * turn(1) + flight * (8.0f + 30.0f * turn(2));
                const Vec3f axis = centre.z > 0.0045f ? normalized(Vec3f{turn(3) - 0.5f, turn(4) - 0.5f, turn(5) - 0.5f}, Vec3f{0, 0, 1}) : Vec3f{0, 0, 1};
                const Vec3f u = normalized(cross(axis, std::abs(axis.z) < 0.9f ? Vec3f{0, 0, 1} : Vec3f{1, 0, 0})), w = cross(axis, u);
                const float c = std::cos(angle), sn = std::sin(angle), r = 0.6f * piece.size;
                const Vec3f a = centre + (u * c + w * sn) * r, b = centre + (u * (c * -0.5f - sn * 0.866f) + w * (sn * -0.5f + c * 0.866f)) * r,
                            d = centre + (u * (c * -0.5f + sn * 0.866f) + w * (sn * -0.5f - c * 0.866f)) * (r * (0.6f + 0.8f * turn(6)));
                const std::array<std::uint8_t, 4> colour{150, 205, 200, 255};
                indices.push_back(vertex(a, axis, a, colour, shard));
                indices.push_back(vertex(b, axis, b, colour, shard));
                indices.push_back(vertex(d, axis, d, colour, shard));
            }

        const auto vehicleOpaque = static_cast<std::uint32_t>(indices.size()) - opaqueFirst;

        // The obstacle; the plane where two vehicles meet is not one to show.
        if (options.obstacle && !scene.opponent) {
            const Obstacle& obstacle = scene.obstacle;
            const std::array<std::uint8_t, 4> grey{186, 184, 178, 255};
            switch (obstacle.kind) {
            case ObstacleKind::surface: break;  // where two vehicles meet: nothing stands there
            case ObstacleKind::rigidWall: box(obstacle.centre, obstacle.halfExtent, obstacle.yaw, grey, concrete); break;
            case ObstacleKind::rigidBarrier: box(obstacle.centre, obstacle.halfExtent, obstacle.yaw, {70, 78, 92, 255}, steel); break;
            case ObstacleKind::pole: {
                constexpr int segments = 28;
                const double top = obstacle.centre.z + obstacle.halfExtent.z;
                for (int s = 0; s < segments; ++s) {
                    const double a0 = 2 * pi * s / segments, a1 = 2 * pi * (s + 1) / segments;
                    const Vec3 r0{std::cos(a0) * obstacle.radius, std::sin(a0) * obstacle.radius, 0}, r1{std::cos(a1) * obstacle.radius, std::sin(a1) * obstacle.radius, 0};
                    const Vec3 base{obstacle.centre.x, obstacle.centre.y, 0};
                    const std::array<std::uint8_t, 4> colour{205, 172, 40, 255};
                    const std::uint32_t first = vertex(Vec3f(base + r0), Vec3f(normalized(r0)), Vec3f(base + r0), colour, steel);
                    vertex(Vec3f(base + r1), Vec3f(normalized(r1)), Vec3f(base + r1), colour, steel);
                    vertex(Vec3f(base + r1 + Vec3{0, 0, top}), Vec3f(normalized(r1)), Vec3f(base + r1 + Vec3{0, 0, top}), colour, steel);
                    vertex(Vec3f(base + r0 + Vec3{0, 0, top}), Vec3f(normalized(r0)), Vec3f(base + r0 + Vec3{0, 0, top}), colour, steel);
                    for (const std::uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u})
                        indices.push_back(first + i);
                }
                break;
            }
            case ObstacleKind::deformableBarrier: {
                box(obstacle.centre, obstacle.halfExtent, obstacle.yaw, grey, concrete);
                // The honeycomb face, pushed in cell by cell, and the skirt that joins it to the block.
                const Quat rotation = Quat::fromAxisAngle({0, 0, 1}, obstacle.yaw);
                const std::uint32_t ny = obstacle.gridY, nz = obstacle.gridZ;
                const auto crushAt = [&](std::uint32_t cy, std::uint32_t cz) {
                    const std::size_t cell = std::size_t{cz} * ny + cy;
                    return cell < frame.barrierCrush.size() ? static_cast<double>(frame.barrierCrush[cell]) : 0.0;
                };
                const auto point = [&](std::uint32_t iy, std::uint32_t iz, bool pushed) {
                    double depth = 0;
                    if (pushed) {
                        // A corner of the grid follows the deepest of the cells around it.
                        for (const std::uint32_t cy : {iy == 0 ? 0 : iy - 1, std::min(iy, ny - 1)})
                            for (const std::uint32_t cz : {iz == 0 ? 0 : iz - 1, std::min(iz, nz - 1)})
                                depth = std::max(depth, crushAt(cy, cz));
                    }
                    const Vec3 local{-obstacle.halfExtent.x - obstacle.crushDepth + depth, -obstacle.halfExtent.y + 2 * obstacle.halfExtent.y * iy / ny,
                                     -obstacle.halfExtent.z + 2 * obstacle.halfExtent.z * iz / nz};
                    return Vec3f(obstacle.centre + rotation.rotate(local));
                };
                const std::array<std::uint8_t, 4> aluminium{200, 204, 210, 255};
                for (std::uint32_t iz = 0; iz < nz; ++iz)
                    for (std::uint32_t iy = 0; iy < ny; ++iy) {
                        const Vec3f a = point(iy, iz, true), b = point(iy + 1, iz, true), c = point(iy + 1, iz + 1, true), d = point(iy, iz + 1, true);
                        const Vec3f normal = normalized(cross(d - a, b - a), Vec3f{-1, 0, 0});
                        const std::uint32_t first = vertex(a, normal, point(iy, iz, false), aluminium, honeycomb);
                        vertex(b, normal, point(iy + 1, iz, false), aluminium, honeycomb);
                        vertex(c, normal, point(iy + 1, iz + 1, false), aluminium, honeycomb);
                        vertex(d, normal, point(iy, iz + 1, false), aluminium, honeycomb);
                        for (const std::uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u})
                            indices.push_back(first + i);
                    }
                const auto back = [&](std::uint32_t iy, std::uint32_t iz) {
                    const Vec3 local{-obstacle.halfExtent.x, -obstacle.halfExtent.y + 2 * obstacle.halfExtent.y * iy / ny,
                                     -obstacle.halfExtent.z + 2 * obstacle.halfExtent.z * iz / nz};
                    return Vec3f(obstacle.centre + rotation.rotate(local));
                };
                for (std::uint32_t iy = 0; iy < ny; ++iy)
                    for (const std::uint32_t iz : {0u, nz})
                        quad(point(iy, iz, true), point(iy + 1, iz, true), back(iy + 1, iz), back(iy, iz), aluminium, honeycomb);
                for (std::uint32_t iz = 0; iz < nz; ++iz)
                    for (const std::uint32_t iy : {0u, ny})
                        quad(point(iy, iz, true), point(iy, iz + 1, true), back(iy, iz + 1), back(iy, iz), aluminium, honeycomb);
                break;
            }
            }
        }

        // The dummies, their belts and their airbags.
        if (options.occupants)
            for (const OccupantFrame& occupant : what.occupants) {
                const auto shapes = dummyShapes(occupant.dummy);
                // The booster cushion or the child seat under a child.
                for (std::size_t part = 0; part < occupant.device.size(); ++part) {
                    const Vec3f h = occupant.deviceHalf[part];
                    if (h.x <= 0)
                        continue;
                    const auto corner = [&](float x, float y, float z) {
                        return Vec3f(occupant.device[part].position + occupant.device[part].rotation.rotate(Vec3{x * h.x, y * h.y, z * h.z}));
                    };
                    const std::array<std::uint8_t, 4> shell{52, 58, 70, 255};
                    for (const float side : {-1.0f, 1.0f}) {
                        quad(corner(side, -1, -1), corner(side, 1, -1), corner(side, 1, 1), corner(side, -1, 1), shell, plastic);
                        quad(corner(-1, side, -1), corner(1, side, -1), corner(1, side, 1), corner(-1, side, 1), shell, plastic);
                        quad(corner(-1, -1, side), corner(1, -1, side), corner(1, 1, side), corner(-1, 1, side), shell, plastic);
                    }
                }
                for (std::size_t body = 0; body < bodyCount; ++body) {
                    // The head and the pelvis carry the black and yellow targets of a test.
                    const bool marked = body == static_cast<std::size_t>(BodyPart::head) || body == static_cast<std::size_t>(BodyPart::pelvis);
                    ellipsoid(occupant.bodies[body], shapes[body].halfExtent, {238, 176, 32, static_cast<std::uint8_t>(marked ? 255 : 0)}, skin);
                }
                const auto ribbon = [&](std::span<const Vec3f> path) {
                    if (path.size() < 2 || lengthSquared(path.front() - path.back()) < 1e-8f)
                        return;
                    for (std::size_t i = 1; i < path.size(); ++i) {
                        const Vec3f along = path[i] - path[i - 1];
                        Vec3f across = normalized(cross(along, Vec3f{1, 0, 0.3f}), Vec3f{0, 1, 0}) * 0.024f;
                        quad(path[i - 1] - across, path[i - 1] + across, path[i] + across, path[i] - across, {30, 31, 34, 255}, belt);
                    }
                };
                ribbon(occupant.shoulderBelt);
                ribbon(occupant.harness);
                ribbon(occupant.lapBelt);
                if (occupant.airbagRadius > 0) {
                    const double r = occupant.airbagRadius;
                    ellipsoid({Vec3(occupant.airbagCentre), Quat{1, 0, 0, 0}}, {0.8 * r, r, r}, {236, 236, 232, 255}, fabric);
                }
            }
        shadowCount = static_cast<std::uint32_t>(indices.size()) - opaqueFirst;

        // The floor: asphalt in the realistic view, a measuring grid in the others.
        const bool grid = mode != RenderMode::realistic;
        std::uint32_t floorFirst = 0, floorCount = 0;
        if (options.floor) {
            floorFirst = static_cast<std::uint32_t>(indices.size());
            const Vec3f c(Vec3{options.camera.target.x, options.camera.target.y, 0});
            const float e = 90;
            quad(c + Vec3f{-e, -e, 0}, c + Vec3f{e, -e, 0}, c + Vec3f{e, e, 0}, c + Vec3f{-e, e, 0}, {120, 120, 120, 255}, ground);
            floorCount = 6;
        }
        const auto opaqueCount = static_cast<std::uint32_t>(indices.size()) - opaqueFirst - (grid ? floorCount : 0);
        if (mode != RenderMode::wireframe && opaqueCount > 0)
            batches.push_back({Pass::opaque, opaqueFirst, opaqueCount, plain});

        // Lines: the mesh, and the links in the wireframe view.
        if (mode != RenderMode::realistic && (options.edges || mode == RenderMode::wireframe || mode == RenderMode::hiddenLine)) {
            const auto first = static_cast<std::uint32_t>(indices.size());
            // An edge leaves with the last of its triangles.
            const auto gone = [&](std::uint32_t triangle) {
                return triangle < what.triangleFailure.size() && what.triangleFailure[triangle] <= static_cast<float>(frame.time);
            };
            for (std::size_t e = 0; e < edgeTriangles.size(); ++e)
                if (!gone(edgeTriangles[e][0]) || !gone(edgeTriangles[e][1])) {
                    indices.push_back(vehicleFirst + edgeVertices[2 * e]);
                    indices.push_back(vehicleFirst + edgeVertices[2 * e + 1]);
                }
            DrawConstants constants{{1, 1, 1, 1}, {0.0006f, 0, 0, 0}};
            if (mode == RenderMode::hiddenLine)
                constants = {{0.10f, 0.12f, 0.16f, -1.0f}, {0.0006f, 0, 0, 0}};
            else if (mode == RenderMode::xray)
                constants = {{0.75f, 0.88f, 1.0f, -0.16f}, {0.0006f, 0, 0, 0}};
            else if (mode != RenderMode::wireframe)
                constants = {{0, 0, 0, -0.32f}, {0.0006f, 0, 0, 0}};
            batches.push_back({Pass::lines, first, static_cast<std::uint32_t>(indices.size()) - first, constants});
            if (mode == RenderMode::wireframe || mode == RenderMode::xray) {
                const auto linkFirst = static_cast<std::uint32_t>(indices.size());
                for (const std::uint32_t v : linkVertices)
                    indices.push_back(vehicleFirst + v);
                batches.push_back({Pass::lines, linkFirst, static_cast<std::uint32_t>(linkVertices.size()), {{0.35f, 0.85f, 1.0f, -0.9f}, {0.0008f, 0, 0, 0}}});
            }
            if (mode == RenderMode::wireframe && shadowCount > vehicleOpaque)
                // Obstacle and dummies stay solid in the wireframe view, dimmed, so that the mesh reads against them.
                batches.insert(batches.begin(), {Pass::opaque, opaqueFirst + vehicleOpaque, shadowCount - vehicleOpaque, {{0.5f, 0.56f, 0.66f, 1}, {0, 0, 0, 0}}});
        }
        if (grid && floorCount > 0)
            batches.push_back({Pass::transparent, floorFirst, floorCount, {{0.55f, 0.70f, 0.95f, 0.55f}, {0, 1, 0, 0}}});
        if (!transparent.empty() && mode != RenderMode::wireframe) {
            const auto first = static_cast<std::uint32_t>(indices.size());
            indices.insert(indices.end(), transparent.begin(), transparent.end());
            batches.push_back({Pass::transparent, first, static_cast<std::uint32_t>(transparent.size()), plain});
        }
    }

    // ---------------------------------------------------------------------------------------------------------- frame

    Image draw(const RenderScene& what, const RenderOptions& options) {
        const std::uint32_t w = std::clamp(options.width, 16u, 4096u), h = std::clamp(options.height, 16u, 4096u);
        resize(w, h);
        prepare(*what.scene);
        build(what, options);
        reserve(vertexBuffer, vertices.size() * sizeof(Vertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        reserve(indexBuffer, std::max<std::size_t>(indices.size(), 3) * sizeof(std::uint32_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
        std::memcpy(vertexBuffer.mapped, vertices.data(), vertices.size() * sizeof(Vertex));
        std::memcpy(indexBuffer.mapped, indices.data(), indices.size() * sizeof(std::uint32_t));

        const Camera& camera = options.camera;
        const RenderMode mode = options.mode;
        const Vec3 eye = camera.target + Vec3{std::cos(camera.pitch) * std::cos(camera.yaw), std::cos(camera.pitch) * std::sin(camera.yaw), std::sin(camera.pitch)} *
                                             camera.distance;
        const Mat4f view = Mat4f::lookAt(Vec3f(eye), Vec3f(camera.target), {0, 0, 1});
        const Mat4f projection = Mat4f::perspective(static_cast<float>(camera.fieldOfView), static_cast<float>(w) / static_cast<float>(h),
                                                    static_cast<float>(std::max(0.05, camera.distance * 0.02)), 400.0f);
        const Vec3 sun = normalized(Vec3{-0.42, -0.58, 0.70});
        const Mat4f lightView = Mat4f::lookAt(Vec3f(camera.target + sun * 20.0), Vec3f(camera.target), {0, 0, 1});
        const Mat4f lightProjection = Mat4f::orthographic(-7, 7, -7, 7, 1, 40);
        SceneUniforms u{};
        std::ranges::copy((projection * view).m, u.viewProjection);
        std::ranges::copy((lightProjection * lightView).m, u.lightViewProjection);
        const bool realistic = mode == RenderMode::realistic;
        const auto set4 = [](float* target, float a, float b, float c, float d) {
            target[0] = a;
            target[1] = b;
            target[2] = c;
            target[3] = d;
        };
        set4(u.camera, static_cast<float>(eye.x), static_cast<float>(eye.y), static_cast<float>(eye.z), 1);
        set4(u.light, static_cast<float>(sun.x), static_cast<float>(sun.y), static_cast<float>(sun.z), realistic && options.shadows ? 1.0f : 0.0f);
        int surfaceMode = 1;
        switch (mode) {
        case RenderMode::hiddenLine: surfaceMode = 0; break;
        case RenderMode::wireframe:
        case RenderMode::shaded: surfaceMode = 1; break;
        case RenderMode::plasticStrain:
        case RenderMode::stress:
        case RenderMode::deformation: surfaceMode = 2; break;
        case RenderMode::xray: surfaceMode = 3; break;
        case RenderMode::realistic: surfaceMode = 4; break;
        }
        set4(u.parameters, static_cast<float>(surfaceMode), static_cast<float>(std::clamp(options.bands, 0, 32)), 1.0f, 0);
        if (realistic) {
            set4(u.backgroundTop, 0.30f, 0.50f, 0.82f, 1);
            set4(u.backgroundBottom, 0.80f, 0.86f, 0.93f, 1);
        } else {
            set4(u.backgroundTop, 0.105f, 0.125f, 0.17f, 1);
            set4(u.backgroundBottom, 0.02f, 0.025f, 0.04f, 1);
        }
        for (int i = 0; i < 16; ++i) {
            const std::array<float, 3> c = sampleColorScale(options.scale, i / 15.0);
            set4(u.scale[i], c[0], c[1], c[2], 1);
        }
        {
            const Vec3 forward = normalized(camera.target - eye);
            const Vec3 right = normalized(cross(forward, Vec3{0, 0, 1}));
            const Vec3 up = cross(right, forward);
            const double tangent = std::tan(camera.fieldOfView / 2), aspect = static_cast<double>(w) / h;
            const auto put3 = [&](float* target, const Vec3& v) { set4(target, static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z), 0); };
            put3(u.cameraRight, right * (tangent * aspect));
            put3(u.cameraUp, up * tangent);
            put3(u.cameraForward, forward);
        }
        std::memcpy(uniforms.mapped, &u, sizeof(u));

        begin();
        const VkDeviceSize offset = 0;
        const auto viewportOf = [&](std::uint32_t vw, std::uint32_t vh) {
            const VkViewport viewport{0, 0, static_cast<float>(vw), static_cast<float>(vh), 0, 1};
            const VkRect2D scissor{{0, 0}, {vw, vh}};
            vk.CmdSetViewport(commands, 0, 1, &viewport);
            vk.CmdSetScissor(commands, 0, 1, &scissor);
        };
        const auto constants = [&](const DrawConstants& c) {
            vk.CmdPushConstants(commands, layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(c), &c);
        };
        {
            // Depth of the scene seen from the sun.
            VkClearValue clear{};
            clear.depthStencil = {1.0f, 0};
            auto pass = make<VkRenderPassBeginInfo>(VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO);
            pass.renderPass = shadowPass;
            pass.framebuffer = shadowFramebuffer;
            pass.renderArea = {{0, 0}, {shadowSize, shadowSize}};
            pass.clearValueCount = 1;
            pass.pClearValues = &clear;
            vk.CmdBeginRenderPass(commands, &pass, VK_SUBPASS_CONTENTS_INLINE);
            if (realistic && options.shadows && shadowCount > 0) {
                viewportOf(shadowSize, shadowSize);
                vk.CmdBindPipeline(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowPipeline);
                vk.CmdBindDescriptorSets(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
                vk.CmdBindVertexBuffers(commands, 0, 1, &vertexBuffer.buffer, &offset);
                vk.CmdBindIndexBuffer(commands, indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
                vk.CmdDrawIndexed(commands, shadowCount, 1, 0, 0, 0);
            }
            vk.CmdEndRenderPass(commands);
        }
        {
            std::array<VkClearValue, 3> clears{};
            clears[1].depthStencil = {1.0f, 0};
            auto pass = make<VkRenderPassBeginInfo>(VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO);
            pass.renderPass = mainPass;
            pass.framebuffer = framebuffer;
            pass.renderArea = {{0, 0}, {w, h}};
            pass.clearValueCount = static_cast<std::uint32_t>(clears.size());
            pass.pClearValues = clears.data();
            vk.CmdBeginRenderPass(commands, &pass, VK_SUBPASS_CONTENTS_INLINE);
            viewportOf(w, h);
            vk.CmdBindDescriptorSets(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
            vk.CmdBindPipeline(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, skyPipeline);
            constants({{1, 1, 1, 1}, {0, 0, 0, 0}});
            vk.CmdDraw(commands, 3, 1, 0, 0);
            vk.CmdBindVertexBuffers(commands, 0, 1, &vertexBuffer.buffer, &offset);
            vk.CmdBindIndexBuffer(commands, indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
            for (const Pass stage : {Pass::opaque, Pass::lines, Pass::transparent}) {
                vk.CmdBindPipeline(commands, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                   stage == Pass::opaque ? opaquePipeline : stage == Pass::lines ? linePipeline : transparentPipeline);
                for (const Batch& batch : batches)
                    if (batch.pass == stage && batch.count > 0) {
                        constants(batch.constants);
                        vk.CmdDrawIndexed(commands, batch.count, 1, batch.first, 0, 0);
                    }
            }
            vk.CmdEndRenderPass(commands);
        }
        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {w, h, 1};
        vk.CmdCopyImageToBuffer(commands, resolveTarget.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, readback.buffer, 1, &region);
        submit();

        Image image;
        image.width = w;
        image.height = h;
        image.pixels.resize(std::size_t{4} * w * h);
        std::memcpy(image.pixels.data(), readback.mapped, image.pixels.size());
        for (std::size_t i = 3; i < image.pixels.size(); i += 4)
            image.pixels[i] = 255;
        return image;
    }
};

Renderer::Renderer(std::unique_ptr<State> s) : state(std::move(s)) {}
Renderer::~Renderer() = default;
Renderer::Renderer(Renderer&&) noexcept = default;
Renderer& Renderer::operator=(Renderer&&) noexcept = default;

std::expected<Renderer, std::string> Renderer::create() {
    auto state = std::make_unique<State>();
    if (std::string error = state->create(); !error.empty())
        return std::unexpected(std::move(error));
    return Renderer(std::move(state));
}

std::string_view Renderer::device() const {
    return state->deviceName;
}

Image Renderer::draw(const RenderScene& what, const RenderOptions& options) {
    if (!what.scene || !what.frame)
        return {};
    return state->draw(what, options);
}

}  // namespace impactsim
