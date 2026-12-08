#include "filament_context.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include <backend/PixelBufferDescriptor.h>
#include <filament/Fence.h>

namespace our::viewport {
namespace {

filament::Engine::Backend resolve_backend(BackendChoice choice) {
    switch (choice) {
    case BackendChoice::NativeDefault:
#if defined(__APPLE__)
        return filament::Engine::Backend::METAL;
#else
        return filament::Engine::Backend::VULKAN;
#endif
    case BackendChoice::Metal:
        return filament::Engine::Backend::METAL;
    case BackendChoice::Vulkan:
        return filament::Engine::Backend::VULKAN;
    case BackendChoice::OpenGL:
        return filament::Engine::Backend::OPENGL;
    }
    throw std::invalid_argument("unreachable BackendChoice");
}

std::vector<std::uint8_t> read_binary_file_strict(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        throw std::runtime_error("failed to open compiled Filament material: " + path.string());
    }
    const auto end_pos = file.tellg();
    if (end_pos <= 0) {
        throw std::runtime_error("compiled Filament material is empty: " + path.string());
    }
    std::vector<std::uint8_t> buffer(static_cast<std::size_t>(end_pos));
    file.seekg(0, std::ios::beg);
    if (!file.read(reinterpret_cast<char*>(buffer.data()), end_pos)) {
        throw std::runtime_error("failed to read compiled Filament material: " + path.string());
    }
    return buffer;
}

} // namespace

BackendChoice parse_backend_choice(std::string_view raw) {
    if (raw == "default" || raw == "native") {
        return BackendChoice::NativeDefault;
    }
    if (raw == "metal") {
        return BackendChoice::Metal;
    }
    if (raw == "vulkan") {
        return BackendChoice::Vulkan;
    }
    if (raw == "opengl") {
        return BackendChoice::OpenGL;
    }
    throw std::invalid_argument("invalid --backend value '" + std::string(raw) + "' (expected default|metal|vulkan|opengl)");
}

const char* backend_display_name(filament::Engine::Backend backend) noexcept {
    switch (backend) {
    case filament::Engine::Backend::METAL:
        return "Metal";
    case filament::Engine::Backend::VULKAN:
        return "Vulkan";
    case filament::Engine::Backend::OPENGL:
        return "OpenGL";
    case filament::Engine::Backend::WEBGPU:
        return "WebGPU";
    case filament::Engine::Backend::NOOP:
        return "Noop";
    case filament::Engine::Backend::DEFAULT:
        return "Default";
    }
    return "Unknown";
}

FilamentContext FilamentContext::create_windowed(
    void* native_window_handle,
    BackendChoice backend,
    std::filesystem::path material_dir) {
    if (native_window_handle == nullptr) {
        throw std::invalid_argument("create_windowed requires a non-null native_window_handle");
    }
    const auto resolved = resolve_backend(backend);
    auto* engine = filament::Engine::create(resolved);
    if (engine == nullptr) {
        throw std::runtime_error(std::string("Filament Engine::create failed for backend ") + backend_display_name(resolved));
    }
    auto* swap_chain = engine->createSwapChain(native_window_handle);
    if (swap_chain == nullptr) {
        filament::Engine::destroy(&engine);
        throw std::runtime_error("Filament Engine::createSwapChain(window) failed");
    }
    auto* renderer = engine->createRenderer();
    if (renderer == nullptr) {
        engine->destroy(swap_chain);
        filament::Engine::destroy(&engine);
        throw std::runtime_error("Filament Engine::createRenderer() failed");
    }
    return FilamentContext(engine, swap_chain, renderer, engine->getBackend(), std::move(material_dir));
}

FilamentContext FilamentContext::create_headless(
    std::uint32_t width,
    std::uint32_t height,
    BackendChoice backend,
    std::filesystem::path material_dir) {
    if (width == 0 || height == 0) {
        throw std::invalid_argument("create_headless width and height must be > 0");
    }
    const auto resolved = resolve_backend(backend);
    auto* engine = filament::Engine::create(resolved);
    if (engine == nullptr) {
        throw std::runtime_error(std::string("Filament Engine::create failed for backend ") + backend_display_name(resolved));
    }
    auto* swap_chain = engine->createSwapChain(width, height, filament::SwapChain::CONFIG_READABLE);
    if (swap_chain == nullptr) {
        filament::Engine::destroy(&engine);
        throw std::runtime_error("Filament Engine::createSwapChain(headless) failed");
    }
    auto* renderer = engine->createRenderer();
    if (renderer == nullptr) {
        engine->destroy(swap_chain);
        filament::Engine::destroy(&engine);
        throw std::runtime_error("Filament Engine::createRenderer() failed");
    }
    // Disable 60 Hz display frame-pacing on headless offscreen SwapChains (`Renderer.h`: refreshRate = 0).
    filament::Renderer::DisplayInfo headless_display{};
    headless_display.refreshRate = 0.0f;
    renderer->setDisplayInfo(headless_display);
    return FilamentContext(engine, swap_chain, renderer, engine->getBackend(), std::move(material_dir));
}

FilamentContext::FilamentContext(
    filament::Engine* engine,
    filament::SwapChain* swap_chain,
    filament::Renderer* renderer,
    filament::Engine::Backend active_backend,
    std::filesystem::path material_dir) noexcept
    : engine_(engine)
    , swap_chain_(swap_chain)
    , renderer_(renderer)
    , active_backend_(active_backend)
    , material_dir_(std::move(material_dir)) {}

FilamentContext::~FilamentContext() {
    reset();
}

FilamentContext::FilamentContext(FilamentContext&& other) noexcept
    : engine_(std::exchange(other.engine_, nullptr))
    , swap_chain_(std::exchange(other.swap_chain_, nullptr))
    , renderer_(std::exchange(other.renderer_, nullptr))
    , active_backend_(other.active_backend_)
    , material_dir_(std::move(other.material_dir_)) {}

FilamentContext& FilamentContext::operator=(FilamentContext&& other) noexcept {
    if (this != &other) {
        reset();
        engine_ = std::exchange(other.engine_, nullptr);
        swap_chain_ = std::exchange(other.swap_chain_, nullptr);
        renderer_ = std::exchange(other.renderer_, nullptr);
        active_backend_ = other.active_backend_;
        material_dir_ = std::move(other.material_dir_);
    }
    return *this;
}

void FilamentContext::reset() noexcept {
    if (engine_ != nullptr) {
        if (renderer_ != nullptr) {
            engine_->destroy(renderer_);
            renderer_ = nullptr;
        }
        if (swap_chain_ != nullptr) {
            engine_->destroy(swap_chain_);
            swap_chain_ = nullptr;
        }
        filament::Engine::destroy(&engine_);
        engine_ = nullptr;
    }
}

void FilamentContext::recreate_window_swap_chain(void* native_window_handle) {
    if (native_window_handle == nullptr) {
        throw std::invalid_argument("recreate_window_swap_chain requires a non-null native_window_handle");
    }
    if (swap_chain_ != nullptr) {
        engine_->destroy(swap_chain_);
        swap_chain_ = nullptr;
    }
    swap_chain_ = engine_->createSwapChain(native_window_handle);
    if (swap_chain_ == nullptr) {
        throw std::runtime_error("Filament Engine::createSwapChain failed on resize/recreate");
    }
}

filament::Material* FilamentContext::load_material(std::string_view filename) {
    const auto full_path = material_dir_ / filename;
    const auto bytes = read_binary_file_strict(full_path);
    auto* mat = filament::Material::Builder()
                    .package(bytes.data(), bytes.size())
                    .build(*engine_);
    if (mat == nullptr) {
        throw std::runtime_error("Filament Material::Builder::build failed for " + full_path.string());
    }
    return mat;
}

bool FilamentContext::render_views(const std::vector<filament::View*>& views) {
    if (!renderer_->beginFrame(swap_chain_)) {
        return false;
    }
    for (auto* view : views) {
        if (view != nullptr) {
            renderer_->render(view);
        }
    }
    renderer_->endFrame();
    return true;
}

CapturedFrameRgba8 FilamentContext::render_and_capture_rgba8(
    const std::vector<filament::View*>& views,
    std::uint32_t width,
    std::uint32_t height) {
    if (width == 0 || height == 0) {
        throw std::invalid_argument("render_and_capture_rgba8 width and height must be > 0");
    }
    const std::size_t byte_len = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4U;
    CapturedFrameRgba8 out;
    out.width = width;
    out.height = height;
    out.pixels.resize(byte_len, 0);

    // Drain any in-flight GPU command buffers so Filament's async FrameSkipper slot is free.
    engine_->flushAndWait();
    bool began = false;
    for (int attempt = 0; attempt < 20; ++attempt) {
        if (renderer_->beginFrame(swap_chain_)) {
            began = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        engine_->flushAndWait();
    }
    if (!began) {
        throw std::runtime_error("Filament Renderer::beginFrame refused headless frame capture");
    }

    for (auto* view : views) {
        if (view != nullptr) {
            renderer_->render(view);
        }
    }

    bool callback_done = false;
    filament::backend::PixelBufferDescriptor pbd(
        out.pixels.data(),
        byte_len,
        filament::backend::PixelDataFormat::RGBA,
        filament::backend::PixelDataType::UBYTE,
        [](void* /*buf*/, std::size_t /*size*/, void* user) {
            *static_cast<bool*>(user) = true;
        },
        &callback_done);

    // Must invoke `readPixels` between `render(view)` and `endFrame()`.
    renderer_->readPixels(0, 0, width, height, std::move(pbd));
    renderer_->endFrame();
    engine_->flushAndWait();

    if (!callback_done) {
        throw std::runtime_error("Filament readPixels completion callback did not fire after flushAndWait()");
    }

    // OpenGL / Filament readback origin can be bottom-left on OpenGL backends; Metal/Vulkan readback
    // is top-left. Note: we leave raw orientation deterministic or normalize if OpenGL.
    if (active_backend_ == filament::Engine::Backend::OPENGL) {
        const std::size_t row_bytes = static_cast<std::size_t>(width) * 4U;
        std::vector<std::uint8_t> row_tmp(row_bytes);
        for (std::uint32_t y = 0; y < height / 2U; ++y) {
            auto* top = out.pixels.data() + static_cast<std::size_t>(y) * row_bytes;
            auto* bot = out.pixels.data() + static_cast<std::size_t>(height - 1U - y) * row_bytes;
            std::memcpy(row_tmp.data(), top, row_bytes);
            std::memcpy(top, bot, row_bytes);
            std::memcpy(bot, row_tmp.data(), row_bytes);
        }
    }
    return out;
}

void FilamentContext::write_ppm(const CapturedFrameRgba8& frame, const std::filesystem::path& output_path) {
    std::ofstream out(output_path, std::ios::binary);
    if (!out.is_open()) {
        throw std::runtime_error("failed to open PPM output path: " + output_path.string());
    }
    out << "P6\n" << frame.width << ' ' << frame.height << "\n255\n";
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(frame.width) * frame.height * 3U);
    const std::size_t pixel_count = static_cast<std::size_t>(frame.width) * frame.height;
    for (std::size_t i = 0; i < pixel_count; ++i) {
        rgb[i * 3U + 0U] = frame.pixels[i * 4U + 0U];
        rgb[i * 3U + 1U] = frame.pixels[i * 4U + 1U];
        rgb[i * 3U + 2U] = frame.pixels[i * 4U + 2U];
    }
    out.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
    if (!out.good()) {
        throw std::runtime_error("failed writing PPM image bytes to " + output_path.string());
    }
}

} // namespace our::viewport
