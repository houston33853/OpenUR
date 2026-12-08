#include "rmlui_filament_bridge.hpp"

#include "filament_context.hpp"

#include <RmlUi/Core.h>
#include <RmlUi/Core/Context.h>
#include <RmlUi/Core/ElementDocument.h>
#include <RmlUi/Core/FileInterface.h>
#include <RmlUi/Core/Vertex.h>
#include <RmlUi_Platform_SDL.h>
#include <SDL.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <backend/BufferDescriptor.h>
#include <backend/PixelBufferDescriptor.h>
#include <filament/Box.h>
#include <filament/RenderableManager.h>
#include <filament/TextureSampler.h>
#include <filament/TransformManager.h>
#include <filament/Viewport.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/EntityManager.h>

namespace our::viewport {
namespace {

struct RmlGpuVertex {
    filament::math::float3 position; // 12 bytes
    filament::math::float2 uv0;      //  8 bytes
    filament::math::ubyte4 color;    //  4 bytes (RGBA8 premultiplied)
};
static_assert(sizeof(RmlGpuVertex) == 24, "RmlGpuVertex must be tightly packed to 24 bytes");

filament::Texture* create_premultiplied_rgba8_texture(
    filament::Engine& engine,
    std::uint32_t width,
    std::uint32_t height,
    std::vector<std::uint8_t>&& pixels) {
    auto* tex = filament::Texture::Builder()
                    .width(width)
                    .height(height)
                    .levels(1)
                    .format(filament::Texture::InternalFormat::RGBA8)
                    .sampler(filament::Texture::Sampler::SAMPLER_2D)
                    .build(engine);
    if (tex == nullptr) {
        return nullptr;
    }
    const std::size_t byte_size = pixels.size();
    auto* owned = new std::vector<std::uint8_t>(std::move(pixels));
    tex->setImage(
        engine,
        0,
        filament::backend::PixelBufferDescriptor(
            owned->data(),
            byte_size,
            filament::Texture::Format::RGBA,
            filament::Texture::Type::UBYTE,
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<std::uint8_t>*>(user);
            },
            owned));
    return tex;
}

/// Decode uncompressed or RLE-compressed 24/32-bit TGA images (RmlUi's built-in raster image format)
/// into premultiplied top-to-bottom RGBA8 pixels without external decoder dependencies.
bool decode_tga_premultiplied_rgba8(
    const std::vector<std::uint8_t>& raw,
    std::uint32_t& out_w,
    std::uint32_t& out_h,
    std::vector<std::uint8_t>& out_rgba) {
    if (raw.size() < 18U) {
        return false;
    }
    const std::uint8_t id_len = raw[0];
    const std::uint8_t color_map_type = raw[1];
    const std::uint8_t image_type = raw[2];
    if (color_map_type != 0 || (image_type != 2 && image_type != 10)) {
        return false;
    }

    const std::uint16_t width =
        static_cast<std::uint16_t>(raw[12]) | (static_cast<std::uint16_t>(raw[13]) << 8U);
    const std::uint16_t height =
        static_cast<std::uint16_t>(raw[14]) | (static_cast<std::uint16_t>(raw[15]) << 8U);
    const std::uint8_t bpp = raw[16];
    const std::uint8_t descriptor = raw[17];
    if (width == 0 || height == 0 || (bpp != 24 && bpp != 32)) {
        return false;
    }

    const std::size_t bytes_per_pixel = bpp / 8U;
    const std::size_t pixel_count = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    std::size_t cursor = 18U + static_cast<std::size_t>(id_len);
    if (cursor > raw.size()) {
        return false;
    }

    std::vector<std::uint8_t> decoded(pixel_count * 4U);
    auto write_bgra_premult = [&](std::size_t dst_pixel, const std::uint8_t* src) {
        const std::uint8_t b = src[0];
        const std::uint8_t g = src[1];
        const std::uint8_t r = src[2];
        const std::uint8_t a = (bytes_per_pixel == 4U) ? src[3] : 255U;
        decoded[dst_pixel * 4U + 0U] = static_cast<std::uint8_t>((static_cast<unsigned>(r) * a + 127U) / 255U);
        decoded[dst_pixel * 4U + 1U] = static_cast<std::uint8_t>((static_cast<unsigned>(g) * a + 127U) / 255U);
        decoded[dst_pixel * 4U + 2U] = static_cast<std::uint8_t>((static_cast<unsigned>(b) * a + 127U) / 255U);
        decoded[dst_pixel * 4U + 3U] = a;
    };

    if (image_type == 2) {
        if (cursor + pixel_count * bytes_per_pixel > raw.size()) {
            return false;
        }
        for (std::size_t p = 0; p < pixel_count; ++p) {
            write_bgra_premult(p, &raw[cursor + p * bytes_per_pixel]);
        }
    } else {
        std::size_t p = 0;
        while (p < pixel_count) {
            if (cursor >= raw.size()) {
                return false;
            }
            const std::uint8_t packet = raw[cursor++];
            const std::size_t run = static_cast<std::size_t>(packet & 0x7FU) + 1U;
            if (p + run > pixel_count) {
                return false;
            }
            if ((packet & 0x80U) != 0U) {
                if (cursor + bytes_per_pixel > raw.size()) {
                    return false;
                }
                for (std::size_t k = 0; k < run; ++k) {
                    write_bgra_premult(p++, &raw[cursor]);
                }
                cursor += bytes_per_pixel;
            } else {
                if (cursor + run * bytes_per_pixel > raw.size()) {
                    return false;
                }
                for (std::size_t k = 0; k < run; ++k) {
                    write_bgra_premult(p++, &raw[cursor]);
                    cursor += bytes_per_pixel;
                }
            }
        }
    }

    // Standard TGA defaults to bottom-left origin unless bit 5 (`0x20`) of descriptor is set.
    const bool top_origin = (descriptor & 0x20U) != 0U;
    out_rgba.resize(pixel_count * 4U);
    const std::size_t row_bytes = static_cast<std::size_t>(width) * 4U;
    for (std::uint32_t y = 0; y < height; ++y) {
        const std::uint32_t src_y = top_origin ? y : (static_cast<std::uint32_t>(height) - 1U - y);
        std::memcpy(
            &out_rgba[static_cast<std::size_t>(y) * row_bytes],
            &decoded[static_cast<std::size_t>(src_y) * row_bytes],
            row_bytes);
    }
    out_w = width;
    out_h = height;
    return true;
}

SystemInterface_SDL& shared_system_interface() {
    static SystemInterface_SDL instance;
    return instance;
}

} // namespace

RmlUiFilamentBridge::RmlUiFilamentBridge(
    FilamentContext& ctx,
    SDL_Window* sdl_window,
    std::uint32_t logical_width,
    std::uint32_t logical_height,
    std::uint32_t drawable_width,
    std::uint32_t drawable_height,
    std::filesystem::path ui_root_dir)
    : ctx_(ctx)
    , sdl_window_(sdl_window)
    , ui_root_dir_(std::move(ui_root_dir)) {
    auto& sys = shared_system_interface();
    sys.SetWindow(sdl_window_);

    if (Rml::GetRenderInterface() == nullptr) {
        Rml::SetSystemInterface(&sys);
        Rml::SetRenderInterface(this);
        if (!Rml::Initialise()) {
            throw std::runtime_error("Rml::Initialise() failed");
        }
        owns_rml_runtime_ = true;
    }

    load_system_cjk_and_ui_fonts();

    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    ui_scene_ = engine.createScene();
    ui_view_ = engine.createView();
    ui_camera_entity_ = em.create();
    ui_camera_ = engine.createCamera(ui_camera_entity_);

    ui_material_ = ctx_.load_material("ui_rmlui.filamat");
    white_texture_ = create_premultiplied_rgba8_texture(
        engine,
        1U,
        1U,
        std::vector<std::uint8_t>{255U, 255U, 255U, 255U});
    if (white_texture_ == nullptr) {
        throw std::runtime_error("Failed to create 1x1 white fallback texture for RmlUi");
    }

    ui_view_->setScene(ui_scene_);
    ui_view_->setCamera(ui_camera_);
    ui_view_->setPostProcessingEnabled(false);
    ui_view_->setShadowingEnabled(false);
    ui_view_->setBlendMode(filament::View::BlendMode::TRANSLUCENT);

    context_ = Rml::CreateContext(
        "our_viewport_ui",
        Rml::Vector2i(
            static_cast<int>(std::max(1U, drawable_width)),
            static_cast<int>(std::max(1U, drawable_height))),
        this);
    if (context_ == nullptr) {
        throw std::runtime_error("Rml::CreateContext('our_viewport_ui') returned nullptr");
    }

    resize(logical_width, logical_height, drawable_width, drawable_height);
}

RmlUiFilamentBridge::~RmlUiFilamentBridge() {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    // Unload RmlUi context FIRST while RenderInterface (`this`) and `engine` are alive
    // so all compiled geometry and font/image textures trigger `ReleaseGeometry` / `ReleaseTexture`.
    if (context_ != nullptr) {
        Rml::RemoveContext(context_->GetName());
        context_ = nullptr;
    }
    if (owns_rml_runtime_) {
        Rml::Shutdown();
        Rml::SetRenderInterface(nullptr);
        Rml::SetSystemInterface(nullptr);
        owns_rml_runtime_ = false;
    } else {
        Rml::ReleaseCompiledGeometry(this);
        Rml::ReleaseTextures(this);
    }

    engine.flushAndWait();

    if (ui_view_ != nullptr) {
        ui_view_->setCamera(nullptr);
        ui_view_->setScene(nullptr);
    }

    clear_active_draw_entities();
    flush_deferred_destructions(true);

    for (auto* mi : material_pool_) {
        engine.destroy(mi);
    }
    material_pool_.clear();

    if (white_texture_ != nullptr) {
        engine.destroy(white_texture_);
        white_texture_ = nullptr;
    }
    if (ui_material_ != nullptr) {
        engine.destroy(ui_material_);
        ui_material_ = nullptr;
    }
    if (ui_view_ != nullptr) {
        engine.destroy(ui_view_);
        ui_view_ = nullptr;
    }
    if (ui_scene_ != nullptr) {
        engine.destroy(ui_scene_);
        ui_scene_ = nullptr;
    }
    if (ui_camera_ != nullptr) {
        engine.destroyCameraComponent(ui_camera_entity_);
        em.destroy(ui_camera_entity_);
        ui_camera_ = nullptr;
    }
}

void RmlUiFilamentBridge::load_system_cjk_and_ui_fonts() {
    struct FontCandidate {
        const char* path;
        bool fallback;
    };
    // Probe OS native clean UI & CJK fonts without bundling large font files in Git (`DESIGN_RATIONALE §2.3`).
    static constexpr std::array<FontCandidate, 8> kCandidates = {{
#if defined(__APPLE__)
        {"/System/Library/Fonts/Supplemental/Arial.ttf", false},
        {"/System/Library/Fonts/SFNS.ttf", false},
        {"/System/Library/Fonts/PingFang.ttc", true},
        {"/System/Library/Fonts/STHeiti Medium.ttc", true},
        {"/System/Library/Fonts/Supplemental/Arial Unicode.ttf", true},
#elif defined(_WIN32)
        {"C:/Windows/Fonts/segoeui.ttf", false},
        {"C:/Windows/Fonts/msjh.ttc", true},
        {"C:/Windows/Fonts/msyh.ttc", true},
        {"C:/Windows/Fonts/arial.ttf", false},
#else
        {"/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", false},
        {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", true},
        {"/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf", false},
        {"/usr/share/fonts/truetype/noto/NotoSansMono-Regular.ttf", true},
#endif
    }};

    bool loaded_any = false;
    for (const auto& candidate : kCandidates) {
        if (candidate.path == nullptr) {
            continue;
        }
        std::error_code ec;
        if (std::filesystem::is_regular_file(candidate.path, ec)) {
            if (Rml::LoadFontFace(candidate.path, candidate.fallback)) {
                loaded_any = true;
            }
        }
    }
    if (!loaded_any) {
        throw std::runtime_error(
            "RmlUiFilamentBridge could not load any OS TrueType/OpenType UI font for FreeType");
    }
}

void RmlUiFilamentBridge::resize(
    std::uint32_t logical_width,
    std::uint32_t logical_height,
    std::uint32_t drawable_width,
    std::uint32_t drawable_height) {
    logical_w_ = std::max(1U, logical_width);
    logical_h_ = std::max(1U, logical_height);
    drawable_w_ = std::max(1U, drawable_width);
    drawable_h_ = std::max(1U, drawable_height);

    const float dp_ratio =
        std::max(1.0f, static_cast<float>(drawable_w_) / static_cast<float>(logical_w_));

    if (context_ != nullptr) {
        context_->SetDimensions(
            Rml::Vector2i(static_cast<int>(drawable_w_), static_cast<int>(drawable_h_)));
        context_->SetDensityIndependentPixelRatio(dp_ratio);
    }

    ui_view_->setViewport({0, 0, drawable_w_, drawable_h_});
    // Top-left (0, 0) to bottom-right (drawable_w, drawable_h) ortho projection matching Rml::Vertex pixel space.
    ui_camera_->setProjection(
        filament::Camera::Projection::ORTHO,
        0.0,
        static_cast<double>(drawable_w_),
        static_cast<double>(drawable_h_),
        0.0,
        -1.0,
        1.0);
}

bool RmlUiFilamentBridge::process_sdl_event(const SDL_Event& event) {
    if (context_ == nullptr || sdl_window_ == nullptr) {
        return true;
    }

    // Resize is driven explicitly by `resize(logical, drawable)` so Retina drawable dimensions are preserved.
    if (event.type == SDL_WINDOWEVENT &&
        (event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
         event.window.event == SDL_WINDOWEVENT_RESIZED)) {
        return true;
    }

    SDL_Event scaled = event;
    if (scaled.type == SDL_MOUSEMOTION) {
        const double sx = static_cast<double>(drawable_w_) / static_cast<double>(logical_w_);
        const double sy = static_cast<double>(drawable_h_) / static_cast<double>(logical_h_);
        scaled.motion.x = static_cast<Sint32>(std::lround(static_cast<double>(event.motion.x) * sx));
        scaled.motion.y = static_cast<Sint32>(std::lround(static_cast<double>(event.motion.y) * sy));
    }
    return RmlSDL::InputEventHandler(context_, sdl_window_, scaled);
}

Rml::DataModelConstructor RmlUiFilamentBridge::create_data_model(const std::string& name) {
    if (context_ == nullptr) {
        throw std::runtime_error("Cannot create RmlUi DataModel before Rml::Context is initialized");
    }
    auto ctor = context_->CreateDataModel(name);
    if (!ctor) {
        throw std::runtime_error("Rml::Context::CreateDataModel failed for '" + name + "'");
    }
    return ctor;
}

Rml::ElementDocument* RmlUiFilamentBridge::load_and_show_document(const std::string& relative_rml_path) {
    if (context_ == nullptr) {
        throw std::runtime_error("Rml::Context is null");
    }
    const std::filesystem::path full_path = (ui_root_dir_ / relative_rml_path).lexically_normal();
    std::error_code ec;
    if (!std::filesystem::is_regular_file(full_path, ec)) {
        throw std::runtime_error("Missing RML document: " + full_path.string());
    }
    Rml::ElementDocument* doc = context_->LoadDocument(full_path.string());
    if (doc == nullptr) {
        throw std::runtime_error("Rml::Context::LoadDocument failed for " + full_path.string());
    }
    doc->Show();
    return doc;
}

Rml::ElementDocument* RmlUiFilamentBridge::load_and_show_rml_memory(
    const std::string& rml_markup,
    const std::string& source_url) {
    if (context_ == nullptr) {
        throw std::runtime_error("Rml::Context is null");
    }
    Rml::ElementDocument* doc = context_->LoadDocumentFromMemory(rml_markup, source_url);
    if (doc == nullptr) {
        throw std::runtime_error("Rml::Context::LoadDocumentFromMemory failed for " + source_url);
    }
    doc->Show();
    return doc;
}

void RmlUiFilamentBridge::clear_active_draw_entities() {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    for (const utils::Entity e : active_draw_entities_) {
        if (ui_scene_ != nullptr) {
            ui_scene_->remove(e);
        }
        engine.destroy(e);
        em.destroy(e);
    }
    active_draw_entities_.clear();
}

void RmlUiFilamentBridge::ensure_material_instances(std::size_t count) {
    filament::TextureSampler sampler(
        filament::TextureSampler::MinFilter::LINEAR,
        filament::TextureSampler::MagFilter::LINEAR,
        filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
    while (material_pool_.size() < count) {
        auto* mi = ui_material_->createInstance();
        mi->setParameter("uiTexture", white_texture_, sampler);
        mi->setParameter(
            "clipRect",
            filament::math::float4{-1.0e6f, -1.0e6f, 1.0e6f, 1.0e6f});
        material_pool_.push_back(mi);
    }
}

void RmlUiFilamentBridge::enqueue_deferred_destruction(std::function<void(filament::Engine&)> fn) {
    // Keep GPU buffers alive across triple-buffered swapchain frames before destroying.
    deferred_destructions_.push_back(PendingGpuDestruction{
        .ready_after_frame = frame_seq_ + 3ULL,
        .destroy_fn = std::move(fn),
    });
}

void RmlUiFilamentBridge::flush_deferred_destructions(bool force_all) {
    auto& engine = ctx_.engine();
    auto it = deferred_destructions_.begin();
    while (it != deferred_destructions_.end()) {
        if (force_all || frame_seq_ >= it->ready_after_frame) {
            it->destroy_fn(engine);
            it = deferred_destructions_.erase(it);
        } else {
            ++it;
        }
    }
}

void RmlUiFilamentBridge::update_and_render() {
    ++frame_seq_;
    flush_deferred_destructions(false);

    clear_active_draw_entities();
    material_cursor_ = 0;
    draw_call_count_ = 0;
    scissor_enabled_ = false;
    has_active_transform_ = false;

    if (context_ != nullptr) {
        context_->Update();
        context_->Render();
    }
}

void RmlUiFilamentBridge::clear_interaction_state() noexcept {
    if (context_ == nullptr) {
        return;
    }
    (void)context_->ProcessMouseLeave();
    if (Rml::Element* focus = context_->GetFocusElement();
        focus != nullptr && focus != context_->GetRootElement()) {
        focus->Blur();
    }
}

bool RmlUiFilamentBridge::wants_capture_mouse() const noexcept {
    if (context_ == nullptr) {
        return false;
    }
    if (context_->IsMouseInteracting()) {
        return true;
    }
    const Rml::Element* hover = context_->GetHoverElement();
    const Rml::Element* root = context_->GetRootElement();
    return (hover != nullptr && hover != root);
}

bool RmlUiFilamentBridge::wants_capture_keyboard() const noexcept {
    if (context_ == nullptr) {
        return false;
    }
    const Rml::Element* focus = context_->GetFocusElement();
    const Rml::Element* root = context_->GetRootElement();
    return (focus != nullptr && focus != root);
}

Rml::CompiledGeometryHandle RmlUiFilamentBridge::CompileGeometry(
    Rml::Span<const Rml::Vertex> vertices,
    Rml::Span<const int> indices) {
    if (vertices.empty() || indices.empty()) {
        return 0;
    }

    auto& engine = ctx_.engine();
    const auto vcount = static_cast<std::uint32_t>(vertices.size());
    const auto icount = static_cast<std::uint32_t>(indices.size());

    auto* gpu_verts = new std::vector<RmlGpuVertex>(vcount);
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Rml::Vertex& src = vertices[i];
        (*gpu_verts)[i] = RmlGpuVertex{
            .position = filament::math::float3{src.position.x, src.position.y, 0.0f},
            .uv0 = filament::math::float2{src.tex_coord.x, src.tex_coord.y},
            .color = filament::math::ubyte4{
                src.colour.red,
                src.colour.green,
                src.colour.blue,
                src.colour.alpha,
            },
        };
    }

    auto* gpu_indices = new std::vector<std::uint32_t>(icount);
    for (std::size_t i = 0; i < indices.size(); ++i) {
        (*gpu_indices)[i] = static_cast<std::uint32_t>(indices[i]);
    }

    auto* vb = filament::VertexBuffer::Builder()
                   .vertexCount(vcount)
                   .bufferCount(1)
                   .attribute(
                       filament::VertexAttribute::POSITION,
                       0,
                       filament::VertexBuffer::AttributeType::FLOAT3,
                       offsetof(RmlGpuVertex, position),
                       sizeof(RmlGpuVertex))
                   .attribute(
                       filament::VertexAttribute::UV0,
                       0,
                       filament::VertexBuffer::AttributeType::FLOAT2,
                       offsetof(RmlGpuVertex, uv0),
                       sizeof(RmlGpuVertex))
                   .attribute(
                       filament::VertexAttribute::COLOR,
                       0,
                       filament::VertexBuffer::AttributeType::UBYTE4,
                       offsetof(RmlGpuVertex, color),
                       sizeof(RmlGpuVertex))
                   .normalized(filament::VertexAttribute::COLOR)
                   .build(engine);
    vb->setBufferAt(
        engine,
        0,
        filament::backend::BufferDescriptor(
            gpu_verts->data(),
            gpu_verts->size() * sizeof(RmlGpuVertex),
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<RmlGpuVertex>*>(user);
            },
            gpu_verts));

    auto* ib = filament::IndexBuffer::Builder()
                   .indexCount(icount)
                   .bufferType(filament::IndexBuffer::IndexType::UINT)
                   .build(engine);
    ib->setBuffer(
        engine,
        filament::backend::BufferDescriptor(
            gpu_indices->data(),
            gpu_indices->size() * sizeof(std::uint32_t),
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<std::uint32_t>*>(user);
            },
            gpu_indices));

    auto* record = new CompiledGeomRecord{
        .vb = vb,
        .ib = ib,
        .index_count = icount,
    };
    return reinterpret_cast<Rml::CompiledGeometryHandle>(record);
}

void RmlUiFilamentBridge::RenderGeometry(
    Rml::CompiledGeometryHandle geometry,
    Rml::Vector2f translation,
    Rml::TextureHandle texture) {
    const auto* record = reinterpret_cast<const CompiledGeomRecord*>(geometry);
    if (record == nullptr || record->vb == nullptr || record->ib == nullptr || record->index_count == 0) {
        return;
    }

    ensure_material_instances(material_cursor_ + 1U);
    auto* mi = material_pool_[material_cursor_++];

    filament::TextureSampler sampler(
        filament::TextureSampler::MinFilter::LINEAR,
        filament::TextureSampler::MagFilter::LINEAR,
        filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
    auto* bound_tex = (texture != 0)
        ? reinterpret_cast<filament::Texture*>(texture)
        : white_texture_;
    mi->setParameter("uiTexture", bound_tex, sampler);

    if (scissor_enabled_) {
        mi->setParameter(
            "clipRect",
            filament::math::float4{
                static_cast<float>(scissor_region_.Left()),
                static_cast<float>(scissor_region_.Top()),
                static_cast<float>(scissor_region_.Right()),
                static_cast<float>(scissor_region_.Bottom()),
            });
    } else {
        mi->setParameter(
            "clipRect",
            filament::math::float4{-1.0e6f, -1.0e6f, 1.0e6f, 1.0e6f});
    }

    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();
    auto& tm = engine.getTransformManager();

    const utils::Entity entity = em.create();
    const auto translate_m = filament::math::mat4f::translation(
        filament::math::float3{translation.x, translation.y, 0.0f});
    const auto final_m = has_active_transform_ ? (active_transform_ * translate_m) : translate_m;
    tm.create(entity, filament::TransformManager::Instance{}, final_m);

    const std::uint16_t blend_order =
        static_cast<std::uint16_t>(std::min<std::size_t>(draw_call_count_, 0x7FFFU));
    filament::RenderableManager::Builder(1)
        .culling(false)
        .castShadows(false)
        .receiveShadows(false)
        .blendOrder(0, blend_order)
        .material(0, mi)
        .geometry(
            0,
            filament::RenderableManager::PrimitiveType::TRIANGLES,
            record->vb,
            record->ib,
            0,
            record->index_count)
        .build(engine, entity);

    ui_scene_->addEntity(entity);
    active_draw_entities_.push_back(entity);
    ++draw_call_count_;
}

void RmlUiFilamentBridge::ReleaseGeometry(Rml::CompiledGeometryHandle geometry) {
    auto* record = reinterpret_cast<CompiledGeomRecord*>(geometry);
    if (record == nullptr) {
        return;
    }
    filament::VertexBuffer* vb = record->vb;
    filament::IndexBuffer* ib = record->ib;
    delete record;

    enqueue_deferred_destruction([vb, ib](filament::Engine& engine) {
        if (vb != nullptr) {
            engine.destroy(vb);
        }
        if (ib != nullptr) {
            engine.destroy(ib);
        }
    });
}

Rml::TextureHandle RmlUiFilamentBridge::LoadTexture(
    Rml::Vector2i& texture_dimensions,
    const Rml::String& source) {
    Rml::FileInterface* file_iface = Rml::GetFileInterface();
    if (file_iface == nullptr) {
        return 0;
    }
    const Rml::FileHandle fh = file_iface->Open(source);
    if (fh == 0) {
        return 0;
    }
    const std::size_t len = file_iface->Length(fh);
    std::vector<std::uint8_t> bytes(len);
    const std::size_t read_bytes = (len > 0) ? file_iface->Read(bytes.data(), len, fh) : 0;
    file_iface->Close(fh);
    if (read_bytes != len || bytes.empty()) {
        return 0;
    }

    std::uint32_t w = 0;
    std::uint32_t h = 0;
    std::vector<std::uint8_t> rgba;
    if (!decode_tga_premultiplied_rgba8(bytes, w, h, rgba)) {
        return 0;
    }
    texture_dimensions.x = static_cast<int>(w);
    texture_dimensions.y = static_cast<int>(h);
    auto* tex = create_premultiplied_rgba8_texture(ctx_.engine(), w, h, std::move(rgba));
    return reinterpret_cast<Rml::TextureHandle>(tex);
}

Rml::TextureHandle RmlUiFilamentBridge::GenerateTexture(
    Rml::Span<const Rml::byte> source,
    Rml::Vector2i source_dimensions) {
    if (source.empty() || source_dimensions.x <= 0 || source_dimensions.y <= 0) {
        return 0;
    }
    const auto w = static_cast<std::uint32_t>(source_dimensions.x);
    const auto h = static_cast<std::uint32_t>(source_dimensions.y);
    const std::size_t expected_bytes = static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U;
    if (source.size() < expected_bytes) {
        return 0;
    }
    std::vector<std::uint8_t> pixels(source.data(), source.data() + expected_bytes);
    auto* tex = create_premultiplied_rgba8_texture(ctx_.engine(), w, h, std::move(pixels));
    return reinterpret_cast<Rml::TextureHandle>(tex);
}

void RmlUiFilamentBridge::ReleaseTexture(Rml::TextureHandle texture) {
    auto* tex = reinterpret_cast<filament::Texture*>(texture);
    if (tex == nullptr) {
        return;
    }
    enqueue_deferred_destruction([tex](filament::Engine& engine) {
        engine.destroy(tex);
    });
}

void RmlUiFilamentBridge::EnableScissorRegion(bool enable) {
    scissor_enabled_ = enable;
}

void RmlUiFilamentBridge::SetScissorRegion(Rml::Rectanglei region) {
    scissor_region_ = region;
}

void RmlUiFilamentBridge::SetTransform(const Rml::Matrix4f* transform) {
    if (transform == nullptr) {
        has_active_transform_ = false;
        return;
    }
    has_active_transform_ = true;
    static_assert(sizeof(active_transform_) == sizeof(float) * 16U, "mat4f must be 16 floats");
    std::memcpy(&active_transform_[0][0], transform->data(), sizeof(float) * 16U);
}

} // namespace our::viewport
