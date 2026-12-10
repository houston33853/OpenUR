# OUR 3D Viewport (`M6` — C++20 + Google Filament + Cesium Native)

跨平台 C++20 3D 行星級與戰術表現客戶端底座（[`ROADMAP.md §2.1a.0–§2.1a.3`](../docs/architecture/ROADMAP.md)），嚴格遵循「客戶端純表演零模擬權威」、「產品代碼零測試數據侵入」與「第三方依賴 100% Vanilla 零魔改」原則。

## 架構與核心能力

- **工具鏈與標準**：C++20（`-std=c++20`）、CMake `>= 3.25`、[`CMakePresets.json`](./CMakePresets.json)（自動導出 `compile_commands.json` 對接倉庫根目錄 [`.clangd`](../.clangd)）。
- **跨平台 PBR 渲染引擎**：官方預編譯 `Google Filament v1.81.1`（Apache-2.0，SHA-256 釘扎；macOS/iOS 原生走 **Apple Metal**，Linux/Windows/Android 原生走 **Vulkan**，上層 C++20 零圖形 API 分叉；`matc --platform all` 將單份 `.mat` 一次性交叉編譯為含 SPIR-V / MSL / GLSL 的通用 `.filamat`）。
- **行星級 WGS84 `OGC 3D Tiles 1.1` 異步橋接（`2.1a.2`）**：
  - 原廠 `Cesium Native v0.67.0` 封裝於符號隔離共享庫 `our_cesium_tiles`（動態符號表白名單僅導出 `our::viewport::*`，徹底消除與 Filament 的 `abseil/zstd/draco/webp/openssl` 符號衝突）；
  - 工作線程執行 glTF 2.0 解碼、雙精度局部質心重定基與 Filament `SurfaceOrientation` 切線四元數預打包，主線程零幾何迴圈阻塞；
  - CPU `f64` 相機相對矩陣減算（`world_ecef - eye_ecef`）與動態海拔近遠裁面，支援從 `28,000 km` 全球軌道平滑下鑽至近地視角；
  - 獨立離線資產生成工具 `our-gen-wgs84-tileset` 於構建期產出外部多級 `OGC 3D Tiles 1.1` 地球數據集（零測試數據寫入產品運行時），同時原生支援 `--tileset-url <https://...|file://...>` 與 `--ion-asset <id> --ion-token <token>` 流送任意真實全球 `3D Tiles 1.1` 服務。
- **萬級硬體實例化與 CSM 級聯陰影（`2.1a.1`）**：按 `Engine::getMaxAutomaticInstances()` 組織空間分塊 `InstanceBuffer` 與 Zhang 實用分割 `1–4` 級聯陰影，支援 `Low / Medium / High / Ultra` 四檔畫質運行期熱切換。
- **雙通道 QUIC 客戶端與單機自動拉起（`2.1b.0` `our_quic_net`）**：
  - 原生 `libngtcp2 + ngtcp2_crypto_ossl + OpenSSL 3 + Protobuf` 封裝於符號隔離共享庫 `our_quic_net`（`SHARED`，`-fvisibility=hidden` + 導出符號白名單，跨 `.dylib` 邊界統一 `noexcept` + [`AbiStatus`](./app/src/abi_status.hpp)）；
  - 可靠雙向 `Stream`（`u32 LE` + `our_protocol.proto`，含 `ServerWelcome.template_catalog` 與 `initial_camera` 表現元數據下發）與不可靠 `Datagram`（`24B Header + N×56B StateFrame`，編譯期 `static_assert` 鎖定字節佈局與亂序去重）；
  - 強制 TLS 1.3 DER SHA-256 指紋釘扎或 CA PEM 驗簽，並內建 `EmbeddedServerProcess` 自動拉起 `our-server --local-mode` 子進程。
- **單一 `RmlUi`（`6.2` + FreeType）聲明式介面體系（`2.1a.3`）**：徹底移除 `Dear ImGui`，全體 UI 統一採用 `.rml` + `.rcss` + C++20 `Rml::DataModelHandle` 雙向響應綁定與 [`RmlUiFilamentBridge`](./app/src/rmlui_filament_bridge.hpp)（含系統漢字/ASCII 自動字型載入、Retina HiDPI 座標對齊、3 幀延遲 GPU 緩衝銷毀與 GPU `clipRect` 裁剪；詳見 [`DESIGN_RATIONALE_AND_VERIFICATION.md §2.4–§2.5`](../docs/architecture/DESIGN_RATIONALE_AND_VERIFICATION.md)）。
- **第三方依賴治理與上游 PR 追蹤**：嚴格維持 100% 原生（Vanilla）零魔改，詳見 [`UPSTREAM_DEPENDENCIES.md`](../docs/UPSTREAM_DEPENDENCIES.md)（含已實證的 `RmlUi 6.2` 裁剪/HiDPI/滾輪問題清冊與上游貢獻建議）及 [`OPERATIONS_AND_CONFIG.md §2.4`](../docs/OPERATIONS_AND_CONFIG.md)。

## 構建、自動化測試與運行

```bash
# 1. 配置並編譯 Release 預設（首次配置會自動透過 cmake/bootstrap_cesium_native.sh 構建緩存原廠 Cesium Native v0.67.0）
cmake -S viewport --preset release
cmake --build viewport/build/release -j

# 2. 執行全套 CTest（離屏 PBR 自檢 + 萬級實例化 CSM 熱切換 + 行星級 WGS84 3D Tiles 1.1 流送/細化/晨昏線驗收）
ctest --test-dir viewport/build/release --output-on-failure -V

# 3. 啟動預設行星級 3D WGS84 地球視口（左鍵拖拽經緯度漫遊、右鍵或 Shift+左鍵俯仰傾斜、滾輪對數縮放、R 復位、1-4 切換畫質、F12 開關診斷面板）
./viewport/build/release/our-viewport

# 4. 流送自定義在線/本地 OGC 3D Tiles 1.1 端點或切換至 10,000 實例 CSM 基準場景
./viewport/build/release/our-viewport --tileset-url https://example.com/tileset.json
./viewport/build/release/our-viewport --scene instanced --benchmark-presets
```
