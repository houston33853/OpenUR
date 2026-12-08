#pragma once

// Thin cross-platform SDL2 native rendering surface (`CAMetalLayer*` on macOS, native window handle on Linux/Windows).

#include <cstdint>
#include <string_view>

struct SDL_Window;

namespace our::viewport {

struct WindowDimensions {
    std::uint32_t logical_width = 0;
    std::uint32_t logical_height = 0;
    std::uint32_t drawable_width = 0;
    std::uint32_t drawable_height = 0;
};

class NativeWindowSdl {
public:
    NativeWindowSdl(std::string_view title, std::uint32_t width, std::uint32_t height);
    ~NativeWindowSdl();

    NativeWindowSdl(const NativeWindowSdl&) = delete;
    NativeWindowSdl& operator=(const NativeWindowSdl&) = delete;

    /// Returns platform-native surface pointer accepted by `filament::Engine::createSwapChain(void*)`.
    [[nodiscard]] void* native_swap_chain_handle() const noexcept { return native_handle_; }
    /// Returns the underlying `SDL_Window*` for `RmlUi` cursor, clipboard, and input event integration.
    [[nodiscard]] SDL_Window* sdl_window() const noexcept { return window_; }

    /// Query current logical window points and HiDPI pixel drawable dimensions (resizes `CAMetalLayer` drawableSize on macOS).
    [[nodiscard]] WindowDimensions query_dimensions() const;

private:
    SDL_Window* window_ = nullptr;
    void* metal_view_ = nullptr;
    void* native_handle_ = nullptr;
};

} // namespace our::viewport
