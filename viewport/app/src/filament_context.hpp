#pragma once

// Canonical RAII wrapper around Google Filament `Engine`, `SwapChain`, `Renderer`,
// `.filamat` binary material loading, and synchronous offscreen RGBA8 readback (`2.1a.0`).

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <filament/Engine.h>
#include <filament/Material.h>
#include <filament/Renderer.h>
#include <filament/SwapChain.h>
#include <filament/View.h>

namespace our::viewport {

/// Explicit rendering backend selection (Fail-Fast: no silent software fallback).
enum class BackendChoice {
    NativeDefault,
    Metal,
    Vulkan,
    OpenGL,
};

/// Parse CLI backend identifier (`"default" | "metal" | "vulkan" | "opengl"`), throwing `std::invalid_argument` on unknown values.
BackendChoice parse_backend_choice(std::string_view raw);

/// Human-readable name for a resolved `filament::Engine::Backend`.
const char* backend_display_name(filament::Engine::Backend backend) noexcept;

/// Captured RGBA8 frame buffer returned by `FilamentContext::render_and_capture_rgba8`.
struct CapturedFrameRgba8 {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    /// Row-major top-to-bottom RGBA8 pixels (`width * height * 4` bytes).
    std::vector<std::uint8_t> pixels;
};

/// Owns the single authoritative `filament::Engine`, active `SwapChain` (windowed or headless), and `Renderer`.
class FilamentContext {
public:
    /// Initialize Filament with a native window surface handle (`CAMetalLayer*` on macOS, native window on Linux/Windows).
    static FilamentContext create_windowed(
        void* native_window_handle,
        BackendChoice backend,
        std::filesystem::path material_dir = OUR_DEFAULT_MATERIAL_DIR);

    /// Initialize Filament with an offscreen headless `SwapChain(width, height)` for CI/smoke tests.
    static FilamentContext create_headless(
        std::uint32_t width,
        std::uint32_t height,
        BackendChoice backend = BackendChoice::NativeDefault,
        std::filesystem::path material_dir = OUR_DEFAULT_MATERIAL_DIR);

    ~FilamentContext();

    FilamentContext(const FilamentContext&) = delete;
    FilamentContext& operator=(const FilamentContext&) = delete;
    FilamentContext(FilamentContext&& other) noexcept;
    FilamentContext& operator=(FilamentContext&& other) noexcept;

    [[nodiscard]] filament::Engine& engine() noexcept { return *engine_; }
    [[nodiscard]] const filament::Engine& engine() const noexcept { return *engine_; }
    [[nodiscard]] filament::Renderer& renderer() noexcept { return *renderer_; }
    [[nodiscard]] filament::SwapChain& swap_chain() noexcept { return *swap_chain_; }
    [[nodiscard]] filament::Engine::Backend active_backend() const noexcept { return active_backend_; }
    [[nodiscard]] const std::filesystem::path& material_dir() const noexcept { return material_dir_; }

    /// Recreate the windowed `SwapChain` when the nativedrawable surface changes or resizes if needed.
    void recreate_window_swap_chain(void* native_window_handle);

    /// Load a compiled `.filamat` package from `material_dir / filename` (Fail-Fast with `std::runtime_error`).
    [[nodiscard]] filament::Material* load_material(std::string_view filename);

    /// Render an ordered list of views (`main_3d_view`, optional `hud_overlay_view`) into the active `SwapChain`.
    /// Returns `true` if the frame was rendered, `false` if `Renderer::beginFrame` requested frame skip.
    bool render_views(const std::vector<filament::View*>& views);

    /// Render `views` and synchronously read back top-to-bottom RGBA8 pixels (`width x height`).
    [[nodiscard]] CapturedFrameRgba8 render_and_capture_rgba8(
        const std::vector<filament::View*>& views,
        std::uint32_t width,
        std::uint32_t height);

    /// Write a `CapturedFrameRgba8` to a binary P6 `.ppm` image file for visual artifact inspection.
    static void write_ppm(const CapturedFrameRgba8& frame, const std::filesystem::path& output_path);

private:
    FilamentContext(
        filament::Engine* engine,
        filament::SwapChain* swap_chain,
        filament::Renderer* renderer,
        filament::Engine::Backend active_backend,
        std::filesystem::path material_dir) noexcept;

    void reset() noexcept;

    filament::Engine* engine_ = nullptr;
    filament::SwapChain* swap_chain_ = nullptr;
    filament::Renderer* renderer_ = nullptr;
    filament::Engine::Backend active_backend_ = filament::Engine::Backend::DEFAULT;
    std::filesystem::path material_dir_;
};

} // namespace our::viewport
