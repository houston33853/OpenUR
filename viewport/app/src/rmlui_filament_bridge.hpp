#pragma once

// Canonical single-UI-system RmlUi (`6.2` + FreeType) -> Google Filament (`View` / `Scene`) bridge (`2.1a.3`).
// Replaces temporary Dear ImGui completely:
// - Implements `Rml::RenderInterface` (`CompileGeometry`, `RenderGeometry`, `ReleaseGeometry`,
//   `LoadTexture`, `GenerateTexture`, `ReleaseTexture`, `EnableScissorRegion`, `SetScissorRegion`, `SetTransform`);
// - Integrates vanilla `SystemInterface_SDL` + `RmlSDL` input mapping with HiDPI retina coordinate scaling;
// - Supports declarative `.rml` + `.rcss` documents, C++20 `Rml::DataModelConstructor` reactive bindings,
//   CJK + Latin system fonts via FreeType, and 3-frame deferred GPU destruction for Vulkan/Metal safety.

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <RmlUi/Core/DataModelHandle.h>
#include <RmlUi/Core/RenderInterface.h>
#include <RmlUi/Core/Types.h>
#include <filament/Camera.h>
#include <filament/IndexBuffer.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/Scene.h>
#include <filament/Texture.h>
#include <filament/VertexBuffer.h>
#include <filament/View.h>
#include <math/mat4.h>
#include <utils/Entity.h>

union SDL_Event;
struct SDL_Window;

namespace Rml {
class Context;
class ElementDocument;
} // namespace Rml

namespace our::viewport {

class FilamentContext;

class RmlUiFilamentBridge final : public Rml::RenderInterface {
public:
    RmlUiFilamentBridge(
        FilamentContext& ctx,
        SDL_Window* sdl_window,
        std::uint32_t logical_width,
        std::uint32_t logical_height,
        std::uint32_t drawable_width,
        std::uint32_t drawable_height,
        std::filesystem::path ui_root_dir = OUR_DEFAULT_UI_DIR);
    ~RmlUiFilamentBridge() override;

    RmlUiFilamentBridge(const RmlUiFilamentBridge&) = delete;
    RmlUiFilamentBridge& operator=(const RmlUiFilamentBridge&) = delete;

    void resize(
        std::uint32_t logical_width,
        std::uint32_t logical_height,
        std::uint32_t drawable_width,
        std::uint32_t drawable_height);

    /// Forward an SDL2 event to the RmlUi context (scaling logical SDL coordinates to drawable pixels).
    /// Returns `true` if RmlUi did NOT consume the event (i.e. event may propagate to the 3D camera controller).
    bool process_sdl_event(const SDL_Event& event);

    /// Construct a reactive `Rml::DataModelConstructor` on the underlying `Rml::Context`.
    Rml::DataModelConstructor create_data_model(const std::string& name);

    /// Load and show an `.rml` document relative to `ui_root_dir` (Fail-Fast `std::runtime_error` if missing/invalid).
    Rml::ElementDocument* load_and_show_document(const std::string& relative_rml_path);

    /// Load and show an inline `.rml` string (useful for focused unit tests or self-contained widgets).
    Rml::ElementDocument* load_and_show_rml_memory(
        const std::string& rml_markup,
        const std::string& source_url = "[memory_rml]");

    /// Evaluate DOM updates, layout, and data-model changes, then submit the orthogonal UI draw list to `ui_view_`.
    void update_and_render();

    /// Clear active hover and keyboard focus (e.g. when hiding the HUD via F12).
    void clear_interaction_state() noexcept;

    [[nodiscard]] bool wants_capture_mouse() const noexcept;
    [[nodiscard]] bool wants_capture_keyboard() const noexcept;
    [[nodiscard]] Rml::Context* rml_context() noexcept { return context_; }
    [[nodiscard]] filament::View* view() noexcept { return ui_view_; }
    [[nodiscard]] std::size_t draw_call_count() const noexcept { return draw_call_count_; }

    // --- `Rml::RenderInterface` overrides ---
    Rml::CompiledGeometryHandle CompileGeometry(
        Rml::Span<const Rml::Vertex> vertices,
        Rml::Span<const int> indices) override;
    void RenderGeometry(
        Rml::CompiledGeometryHandle geometry,
        Rml::Vector2f translation,
        Rml::TextureHandle texture) override;
    void ReleaseGeometry(Rml::CompiledGeometryHandle geometry) override;

    Rml::TextureHandle LoadTexture(
        Rml::Vector2i& texture_dimensions,
        const Rml::String& source) override;
    Rml::TextureHandle GenerateTexture(
        Rml::Span<const Rml::byte> source,
        Rml::Vector2i source_dimensions) override;
    void ReleaseTexture(Rml::TextureHandle texture) override;

    void EnableScissorRegion(bool enable) override;
    void SetScissorRegion(Rml::Rectanglei region) override;
    void SetTransform(const Rml::Matrix4f* transform) override;

private:
    struct CompiledGeomRecord {
        filament::VertexBuffer* vb = nullptr;
        filament::IndexBuffer* ib = nullptr;
        std::uint32_t index_count = 0;
    };

    struct PendingGpuDestruction {
        std::uint64_t ready_after_frame = 0;
        std::function<void(filament::Engine&)> destroy_fn;
    };

    void load_system_cjk_and_ui_fonts();
    void clear_active_draw_entities();
    void ensure_material_instances(std::size_t count);
    void enqueue_deferred_destruction(std::function<void(filament::Engine&)> fn);
    void flush_deferred_destructions(bool force_all);

    FilamentContext& ctx_;
    SDL_Window* sdl_window_ = nullptr;
    std::filesystem::path ui_root_dir_;

    Rml::Context* context_ = nullptr;
    bool owns_rml_runtime_ = false;

    filament::Scene* ui_scene_ = nullptr;
    filament::View* ui_view_ = nullptr;
    filament::Camera* ui_camera_ = nullptr;
    utils::Entity ui_camera_entity_{};

    filament::Material* ui_material_ = nullptr;
    filament::Texture* white_texture_ = nullptr;

    std::vector<filament::MaterialInstance*> material_pool_;
    std::vector<utils::Entity> active_draw_entities_;
    std::size_t material_cursor_ = 0;
    std::size_t draw_call_count_ = 0;

    bool scissor_enabled_ = false;
    Rml::Rectanglei scissor_region_{};
    bool has_active_transform_ = false;
    filament::math::mat4f active_transform_{};

    std::uint64_t frame_seq_ = 0;
    std::vector<PendingGpuDestruction> deferred_destructions_;

    std::uint32_t logical_w_ = 1;
    std::uint32_t logical_h_ = 1;
    std::uint32_t drawable_w_ = 1;
    std::uint32_t drawable_h_ = 1;
};

} // namespace our::viewport
