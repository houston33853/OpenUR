# 第三方依賴治理、問題發現與上游開源改進建議（`UPSTREAM_DEPENDENCIES`）

本文件統一記錄 OpenUR 對所有第三方開源庫的**引入方式、版本釘扎、原生（Vanilla）隔離邊界**，以及在工程實踐中發現的**上游缺陷、設計短板與 PR 貢獻建議**，確保開發期不污染上游源碼，同時將踩坑洞察精準沉澱為可回饋開源社區（特別是 `RmlUi`）的高質量改進方案。

---

## 一、核心治理鐵律（Upstream Vanilla Governance）

1. **上游源碼零侵入（100% Vanilla Policy）**：
   - **不向 Git 倉庫拷貝或提交任何第三方源碼（Zero Vendoring in Git）**。C++ 依賴全部在構建期拉取至被 `.gitignore` 忽略的 `viewport/build/` 目錄下，Rust 與 Python 依賴分別由 `Cargo.lock` 與 `pyproject.toml` 管理。
   - **禁止就地修改（Patch）上游源碼**。凡遇上游 Bug、編譯符號衝突或跨平台行為差異，一律在 OpenUR 自研邊界層（`our_cesium_tiles` 共享庫、`RmlUiFilamentBridge`、`.mat` 著色器或 `.rcss` 樣式表）顯式適配或圍欄隔離，**絕不在緩存目錄直接改源碼製造「本地能跑、CI 必炸」的幽靈狀態**。
2. **結構化回饋與開源貢獻流程**：
   - 本專案維護者具備深厚自研引擎 GUI 與渲染底座經驗，明確願意向 `RmlUi` 等核心開源依賴提交上游改進 PR。
   - 凡在整合或測試過程中以實證代碼確認的上游問題，必須按本文件第五節範本登記**精確檔案路徑、行號、最小復現方法與上游 PR 修復方案**。

---

## 二、全倉庫第三方依賴引入方式與版本清冊

### 2.1 C++20 `our-viewport` 依賴矩陣（`viewport/`）

| 依賴項目 | 固定版本 / 標籤 | 授權 | 引入與構建方式 | 倉庫隔離邊界與是否修改源碼 |
|---|---|---|---|---|
| **Google Filament** | `v1.81.1` | Apache-2.0 | [viewport/CMakeLists.txt](../viewport/CMakeLists.txt) 透過 `FetchContent` 下載官方預編譯 SDK（SHA-256 強校驗），構建期調用 `matc` 交叉編譯 `.mat` | 緩存於 `viewport/build/_deps/filament_sdk-src`（Git 忽略）；**100% 原生零修改** |
| **Cesium Native** + 28 項 `vcpkg` 依賴（含 `libcurl`、`KTX-Software / libktx`、`draco`、`meshoptimizer`） | `v0.67.0` + `vcpkg @ 56bb2411` | Apache-2.0 | [bootstrap_cesium_native.sh](../viewport/cmake/bootstrap_cesium_native.sh) 離倉拉取與編譯至 `viewport/build/_cesium/`，由 [cesium_bridge/CMakeLists.txt](../viewport/cmake/cesium_bridge/CMakeLists.txt) 作用域引入 | **僅由 `SHARED` 庫 `our_cesium_tiles`（導出符號白名單，僅暴露 47 個 `our::viewport::*` 符號，內封 `CesiumTilesetBridge`、`DiskAssetLruCache` 與 `M5` `UnitAssetStreamBridge`）及獨立離線工具 `our_wgs84_tileset_gen` / `our_unit_asset_gen` 內部連結**，徹底隔離 `abseil/zstd/draco/stb/meshoptimizer/libwebp/libktx/libcurl/openssl`；**100% 原生零修改** |
| **RmlUi** | `6.2` | MIT | [viewport/CMakeLists.txt](../viewport/CMakeLists.txt) `FetchContent` 源碼編譯（`SHA256=814c3ff7...`），靜態連結 `rmlui_core`、`rmlui_debugger` 與原生 `Backends/RmlUi_Platform_SDL.cpp` | 緩存於 `viewport/build/_deps/rmlui_src-src`（Git 忽略）；透過 [rmlui_filament_bridge.hpp](../viewport/app/src/rmlui_filament_bridge.hpp) 對接 Filament；**100% 原生零修改** |
| **FreeType** | `2.13.3` | FTL / GPL-2.0 | [viewport/CMakeLists.txt](../viewport/CMakeLists.txt) `FetchContent` 源碼編譯（`SHA256=5c3a8e78...`），作為 `RmlUi` 默認字形光柵化引擎 | 緩存於 `viewport/build/_deps/freetype_src-src`（Git 忽略）；**100% 原生零修改** |
| **SDL2** | 系統預裝 (`>= 2.x`) | Zlib | `find_package(SDL2 CONFIG)` / `pkg_check_modules(sdl2)` 探測宿主機開發包，負責視窗、HiDPI 繪製尺寸查詢與 Metal/Vulkan Surface 創建 | 純平台視窗膠水層（[native_window_sdl.hpp](../viewport/app/src/native_window_sdl.hpp)）；**100% 原生零修改** |
| **ngtcp2 + OpenSSL 3 + Protobuf** | 系統開發包（`libngtcp2 >= 1.x`, `openssl 3.x`, `protobuf`） | MIT / Apache-2.0 / BSD-3-Clause | 由 [quic_bridge/CMakeLists.txt](../viewport/cmake/quic_bridge/CMakeLists.txt) 作用域 `pkg_check_modules` 引入並調用 `protoc` 編譯 [our_protocol.proto](../proto/our_protocol.proto) | **僅由 `SHARED` 庫 `our_quic_net`（導出符號白名單，僅暴露 31 個 `our::viewport::*` 符號）內部連結**，徹底隔離 `absl::lts_*`、`google::protobuf` 與 `OpenSSL 3`；**100% 原生零修改** |

### 2.2 Rust 權威內核與網路工作區依賴（`Cargo.toml`）

- 全部由倉庫根目錄 [Cargo.toml](../Cargo.toml) 與 `Cargo.lock` 嚴格鎖定版本（核心包括：`hecs 0.10`、`glam 0.29`、`quinn 0.11`、`rustls 0.23`、`prost 0.13`、`i_overlay 9.2`、`egui / eframe 0.38`、`tokio 1.43`、`sha2 0.10`、`toml 0.8`），零自改 Fork。

### 2.3 Python 外部策略 SDK 依賴（`sdk/python/pyproject.toml`）

- 由 [sdk/python/pyproject.toml](../sdk/python/pyproject.toml) 聲明純標準 PyPI 依賴（`aioquic>=1.2.0`、`cryptography>=43.0.0`、`grpcio-tools>=1.66.0`、`protobuf>=5.28.0`），推薦使用 `uv` 虛擬環境隔離運行。

---

## 三、`RmlUi 6.2` 實證問題發現與上游 PR 改進建議（`mikke89/RmlUi`）

以下問題均已在 OpenUR `2.1a.3` 構建、無頭渲染像素不變量測試與互動調試中通過閱讀上游源碼及實測像素輸出**100% 實證確認**。

### RML-01：`overflow: hidden` 容器內純 `position: absolute` 溢出子項未觸發硬體裁剪（Scissor Skip）

- **嚴重度**：中高（佈局與裁剪正確性 Bug）
- **上游實證位置**：
  - `Source/Core/Layout/ContainerBox.cpp`（第 `198–201` 行 vs 第 `242` 行，及 `SubmitBox()` / `ClosePositionedElements()` 調用順序）
  - `Source/Core/ElementUtilities.cpp`（第 `147–149` 行 `GetClippingRegion()`）
- **實證根因**：
  1. 在 `ContainerBox.cpp` 中，`SubmitBox()` 已經計算並呼叫 `element->SetScrollableOverflowRectangle(scrollable_overflow_size, false)`（第 `201` 行），隨後 `FlexContainer::Close()`（第 `242` 行）等容器才呼叫 `ClosePositionedElements()` 佈局內部 `position: absolute` 定位元素。
  2. `ElementUtilities::GetClippingRegion()`（第 `147–149` 行）為優化渲染狀態切換，僅當滿足以下任一條件時才將當前元素納入 `SetScissorRegion` 裁剪鏈：
     - `clip_always`（`clip: always;`），或
     - `clipping_element->GetClientWidth() < clipping_element->GetScrollWidth() - 0.5f`，或
     - `clipping_element->GetClientHeight() < clipping_element->GetScrollHeight() - 0.5f`。
  3. 因此，若一個 `overflow: hidden` 容器內**正常文檔流未溢出**，但包含一個明確超過容器邊界的 `position: absolute` 子元素（如折線圖標記、超出 HUD 面板邊框的浮動警示條），`GetScrollWidth()` / `GetScrollHeight()` 仍等於 `ClientWidth` / `ClientHeight`，導致 **`GetClippingRegion` 誤判「無溢出」而徹底跳過硬體 Scissor 裁剪**。
- **OpenUR 當前零侵入對策**：
  - 在 [diagnostics.rcss](../viewport/app/ui/diagnostics.rcss) 中對需強制裁剪絕對定位子項的 `overflow: hidden` 面板顯式聲明 `clip: always;`，並在 [headless_pbr_smoke_test.cpp](../viewport/app/tests/headless_pbr_smoke_test.cpp) 內建立像素邊界溢出血測試，實證開啟 `clip: always` 後溢出像素 `clipped_bleed == 0`。
- **上游 PR 改進建議**：
  - **修復思路**：在 `ClosePositionedElements()` 完成絕對定位子元素盒子放置後，將以當前元素為包含塊（Containing Block）且未豁免裁剪之定位子元素邊界併入 `scrollable_overflow_size`（或記錄 `has_overflowing_positioned_child` 標誌），使 `GetClippingRegion()` 在 `overflow != visible` 時準確觸發 Scissor 裁剪而不需作者額外手寫非標準屬性 `clip: always`。
  - **PR 補充單測**：於 `RmlUi` 上游測試集補充「`overflow: hidden` + 無常規流溢出 + `position: absolute; left: 120%` 子元素」之裁剪矩形斷言。

---

### RML-02：`RmlUi_Platform_SDL.cpp` 在 SDL2 分支將 HiDPI `GetPixelDensity()` 硬編碼為 `1.0f`

- **嚴重度**：中（macOS Retina / Windows HiDPI 座標錯位）
- **上游實證位置**：`Backends/RmlUi_Platform_SDL.cpp` 第 `163` 行（`#else` 即 `RMLUI_SDL_VERSION_MAJOR < 3` 分支）與第 `189–190` 行。
- **實證根因**：
  - 上游為 SDL3 實現了基於 `SDL_GetWindowDisplayScale` 的 `GetPixelDensity()`，但在 SDL2 分支第 `163` 行直接寫死：
    ```cpp
    auto GetPixelDensity = [](SDL_Window* /*target_window*/) { return 1.f; };
    ```
  - 導致在 macOS Retina（`logical = 1280×800`, `drawable = 2560×1600`）下，若引擎層正確以真實物理像素 `SetDimensions(2560, 1600)` + `SetDensityIndependentPixelRatio(2.0f)` 維持銳利字體渲染，直接使用上游 `RmlSDL::InputEventHandler` 會使滑鼠懸停與點擊座標全部落在左上角 `1/4` 區域。
- **OpenUR 當前零侵入對策**：
  - 在 `RmlUiFilamentBridge::resize()` 中主動計算 `drawable / logical` 傳入 `SetDensityIndependentPixelRatio()`，並在 `RmlUiFilamentBridge::process_sdl_event()`（[rmlui_filament_bridge.cpp](../viewport/app/src/rmlui_filament_bridge.cpp)）中按比例將 `SDL_MOUSEMOTION` 邏輯座標縮放為物理畫布座標後再轉交 `RmlSDL::InputEventHandler`。
- **上游 PR 改進建議**：
  - **修復思路**：在 SDL2 分支中，先通過 `SDL_GetWindowSize` 獲取邏輯寬高，再依據視窗 flags（`SDL_WINDOW_METAL` -> `SDL_Metal_GetDrawableSize`、`SDL_WINDOW_VULKAN` -> `SDL_Vulkan_GetDrawableSize`、默認 -> `SDL_GL_GetDrawableSize`）或 `SDL_GetRendererOutputSize` 計算 `float(drawable_w) / float(logical_w)`，替換寫死的 `1.f`；同時注意觸摸與多事件座標的一致縮放。

---

### RML-03：`RmlUi_Platform_SDL.cpp` 在 SDL2 鼠標滾輪處理中截斷高解析度觸控板 `preciseY`

- **嚴重度**：低中（筆電觸控板微幅滾動失靈）
- **上游實證位置**：`Backends/RmlUi_Platform_SDL.cpp` 第 `207–210` 行。
- **實證根因**：
  - SDL2 自 `2.0.18` 起已在 `SDL_MouseWheelEvent` 提供浮點高精細滾動增量 `ev.wheel.preciseY`（OpenUR 3D 相機縮放已使用該欄位）；但上游 `RmlSDL::InputEventHandler` 第 `209` 行仍傳入整數截斷的 `-ev.wheel.y`：
    ```cpp
    result = context->ProcessMouseWheel(float(-ev.wheel.y), GetKeyModifierState());
    ```
  - 在 macOS Trackpad 上緩慢雙指滑動時，`ev.wheel.y` 在單次事件常截斷為 `0`，僅 `preciseY` 為非零小數（如 `0.18f`），造成可滾動 RML 列表在高頻短滑動下響應遲鈍。
- **上游 PR 改進建議**：
  - **修復思路**：使用 `#if SDL_VERSION_ATLEAST(2, 0, 18)` 條件編譯優先讀取 `-ev.wheel.preciseY`（或對 SDL >= 3 / >= 2.0.18 統一 `Rml::Vector2f` 雙軸高精度滾輪傳遞）。

---

### RML-04：脫離範例資產獨立整合時，無預設內置標籤基礎樣式（如 `div` 預設為 `inline`）

- **嚴重度**：低（嵌入集成易錯陷阱 / 文檔建議）
- **實證根因**：
  - HTML/CSS 與瀏覽器引擎預設 `div`、`p`、`h1`、`body` 為 `display: block;`；但 `RmlUi` 核心庫為了極致精簡將所有元素預設為 `display: inline;`，僅在倉庫範例檔案 `Samples/assets/rml.rcss` 中才定義塊級樣式。對大型引擎直接寫純 `.rcss` 而不拷貝範例檔案的團隊而言，極易遭遇 `div` 尺寸塌陷為 `0` 的隱蔽問題。
- **OpenUR 當前零侵入對策**：
  - 在 [diagnostics.rcss](../viewport/app/ui/diagnostics.rcss) 頂部顯式聲明 `html, body, div, header, section, footer, p, h1, h2 { display: block; }` 與統一框模型基礎規則。
- **上游 PR 改進建議**：
  - **貢獻建議**：向官方文檔「Integrating RmlUi / User Agent Stylesheet」章節貢獻一份明確的最小無範例預設 UA RCSS 清單，或提供可選 `Rml::LoadMinimalUserAgentStylesheet()` 輔助標頭。

---

## 四、其他核心依賴之工程限制與改進記錄（`Filament` & `Cesium Native`）

| 編號 | 所屬上游 | 問題現象與工程實證根因 | OpenUR 隔離 / 對策 | 潛在上游改善方向 |
|---|---|---|---|---|
| **FIL-01** | Google Filament `v1.81.1` | 預編譯靜態包內置 `abseil / zstd / draco / meshoptimizer / stb` 與 `Cesium Native` 之 `vcpkg` 同名庫 ABI 衝突 | 建立 `SHARED` 庫 `our_cesium_tiles` 配合 `-Wl,-exported_symbol` / `--exclude-libs,ALL` 嚴格物理隔離 | 上游發布頁若能同時提供獨立無第三方內聯或全符號命名空間隔離變體，可大幅降低大型 C++ 引擎融合成本 |
| **FIL-02** | Google Filament `v1.81.1` | ① `filament::Box{a, b}` 聚合構造為 `{center, halfExtent}` 而非 `{min, max}`；② `getUV0()` 預設執行 glTF `1.0 - v` 垂直翻轉；③ 無頭渲染需 `DisplayInfo::refreshRate = 0.0f` | 代碼規範強制 `filament::Box{}.set(bmin, bmax)`；UI 著色器 [ui_rmlui.mat](../viewport/app/materials/ui_rmlui.mat) 顯式執行 `vec2(uv.x, 1.0 - uv.y)` 與預乘 Alpha 合成；離屏通道停用幀率節流並 `flushAndWait()` | 改善 `filament::Box` 構造註解告警或在靜態分析文檔突出顯示無頭離屏渲染最佳實踐 |
| **FIL-03** | Google Filament `v1.81.1` | 官方 `mac.tgz` 預編譯靜態庫（`libfilament.a`/`libabseil.a`）內嵌了 `private-extern` 隱藏可見性的 `std::exception` / `std::invalid_argument` RTTI 表（`__ZTISt*`、`__ZTSSt*`），覆蓋主執行檔對系統 `libc++.1.dylib` 的動態導入；在 macOS ARM64 `libc++abi` 指針相等 RTTI 優化下，任何獨立 `SHARED` 庫跨 `.dylib` 邊界拋出標準異常均會因 `__type_name` 地址不等而無法被 `catch`，直接觸發 `std::terminate` | 抽出共用的 [abi_status.hpp](../viewport/app/src/abi_status.hpp)，要求所有 `SHARED` 隔離庫（[quic_session_bridge.hpp](../viewport/app/src/quic_session_bridge.hpp) 與 [cesium_tiles_bridge.hpp](../viewport/app/src/cesium_tiles_bridge.hpp)）跨 `.dylib` 匯出入口強制 `noexcept`，可失敗工廠改回傳 `AbiStatus` 再由標頭內聯包裝函數於呼叫方自身編譯單元內拋出 | 上游構建 `mac.tgz` 靜態 SDK 時不應把標準庫 `std::*` 的 RTTI 符號封裝為 `private-extern` 覆寫宿主 `libc++.1.dylib` |
| **CES-01** | Cesium Native `v0.67.0` | 未呼叫 `CesiumGltfConverters::registerAllConverterTypes()` 時，載入 `.glb` 瓦片靜默失敗並拋出誤導性的 JSON 解析錯誤 `Invalid value at byte offset 0` | [cesium_tiles_bridge.cpp](../viewport/app/src/cesium_tiles_bridge.cpp) 初始化時強制註冊所有轉換器 | 當檢測到 `glTF` 二進位魔數 (`0x46546C67`) 而轉換器表為空時，應 Fail-Fast 明確報錯「未註冊 glTF 二進位轉換器」而非嘗試當作 JSON 解析 |
| **CES-02** | Cesium Native `v0.67.0` (`vcpkg`) | `vcpkg` 靜態庫內的純 C / ASM 目標檔（如 `zstd`、`libwebp`、`libktx`、`curl`、`openssl`）無視編譯期 `-fvisibility=hidden` | 依靠共享庫連結器邊界（Export Allowlist）把全部內部符號鎖死在 `.so/.dylib` 內部，動態符號表僅暴露 47 個 `our::viewport::*` 函數（`nm -gU` 自動化測試強校驗） | 上游 `extern/vcpkg` 工具鏈可補充顯式導出隔離輔助靶標 |

---

## 五、新問題登記範本（Issue Entry Template）

後續在開發中發現任何第三方庫的缺陷、性能瓶頸或功能缺口，請複製以下結構追加至對應依賴章節，並於對話中明確提醒架構師／維護者評估貢獻 PR：

```markdown
### <LIB>-XX：<一句話準確概括問題現象>
- **嚴重度**：<高 / 中 / 低>（<影響維度>）
- **上游實證位置**：`<上游檔案路徑>:<起止行號>`（必須確認當前使用的是 100% 原生代碼）
- **實證根因**：<結合上游原始邏輯與實測現象給出嚴謹推理>
- **OpenUR 當前零侵入對策**：<橋接層 / 配置 / 自動化斷言位置>
- **上游 PR 改進建議**：<最小改動點、相容性風險分析、建議補齊的上游單元測試>
```
