#include "native_window_sdl.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#include <SDL.h>
#include <SDL_metal.h>
#include <SDL_syswm.h>

namespace our::viewport {

NativeWindowSdl::NativeWindowSdl(std::string_view title, std::uint32_t width, std::uint32_t height) {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS) != 0) {
        throw std::runtime_error(std::string("SDL_Init failed: ") + SDL_GetError());
    }

    std::uint32_t flags = SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
#if defined(__APPLE__)
    flags |= SDL_WINDOW_METAL;
#endif

    window_ = SDL_CreateWindow(
        std::string(title).c_str(),
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        static_cast<int>(width),
        static_cast<int>(height),
        flags);
    if (window_ == nullptr) {
        SDL_Quit();
        throw std::runtime_error(std::string("SDL_CreateWindow failed: ") + SDL_GetError());
    }

#if defined(__APPLE__)
    metal_view_ = SDL_Metal_CreateView(window_);
    if (metal_view_ == nullptr) {
        SDL_DestroyWindow(window_);
        SDL_Quit();
        throw std::runtime_error(std::string("SDL_Metal_CreateView failed: ") + SDL_GetError());
    }
    native_handle_ = SDL_Metal_GetLayer(metal_view_);
#else
    SDL_SysWMinfo wmi{};
    SDL_VERSION(&wmi.version);
    if (SDL_GetWindowWMInfo(window_, &wmi) != SDL_TRUE) {
        SDL_DestroyWindow(window_);
        SDL_Quit();
        throw std::runtime_error(std::string("SDL_GetWindowWMInfo failed: ") + SDL_GetError());
    }
#if defined(_WIN32)
    native_handle_ = static_cast<void*>(wmi.info.win.window);
#elif defined(SDL_VIDEO_DRIVER_X11)
    native_handle_ = reinterpret_cast<void*>(static_cast<std::uintptr_t>(wmi.info.x11.window));
#endif
#endif

    if (native_handle_ == nullptr) {
        if (metal_view_ != nullptr) {
            SDL_Metal_DestroyView(metal_view_);
        }
        SDL_DestroyWindow(window_);
        SDL_Quit();
        throw std::runtime_error("failed to obtain native GPU surface handle from SDL2 window");
    }
}

NativeWindowSdl::~NativeWindowSdl() {
    if (metal_view_ != nullptr) {
        SDL_Metal_DestroyView(metal_view_);
        metal_view_ = nullptr;
    }
    if (window_ != nullptr) {
        SDL_DestroyWindow(window_);
        window_ = nullptr;
    }
    SDL_Quit();
}

WindowDimensions NativeWindowSdl::query_dimensions() const {
    int lw = 1;
    int lh = 1;
    SDL_GetWindowSize(window_, &lw, &lh);

    int dw = lw;
    int dh = lh;
#if defined(__APPLE__)
    SDL_Metal_GetDrawableSize(window_, &dw, &dh);
#else
    SDL_GL_GetDrawableSize(window_, &dw, &dh);
#endif
    return WindowDimensions{
        .logical_width = static_cast<std::uint32_t>(std::max(1, lw)),
        .logical_height = static_cast<std::uint32_t>(std::max(1, lh)),
        .drawable_width = static_cast<std::uint32_t>(std::max(1, dw)),
        .drawable_height = static_cast<std::uint32_t>(std::max(1, dh)),
    };
}

} // namespace our::viewport
