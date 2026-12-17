# OUR 3D Viewport (`M6` — C++20 + Google Filament + Cesium Native)

跨平台 C++20 3D 行星級與戰術表現客戶端底座（[`ROADMAP.md §2.1a.0–§2.1b.3`](../docs/architecture/ROADMAP.md)），嚴格遵循「客戶端純表演零模擬權威」、「產品代碼零測試數據侵入」與「第三方依賴 100% Vanilla 零魔改」原則。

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
- **四頻時鐘解耦與 `CPU f64 Floating Origin` 動態實體層（`2.1b.1`）**：
  - [`ViewportSessionState`](./app/src/viewport_session_state.hpp) 嚴格分離 `RealTime / SimulationTime / PresentationTime / ReplayTime`、`EntityKey { is_track, id }` 防 ID 碰撞、`120+ Hz` 相位鎖定 C0 連續平滑插值、本地只讀凍幀、`1.4a.0b` 失聯 `Reported` 凍結保護與 `12 Hz` UI 節流；
  - [`DynamicEntityLayer`](./app/src/dynamic_entity_layer.hpp) 於 CPU 端先以 `f64` 執行 `pos_ecef - eye_ecef` 再降轉 `mat4f`（地表 `1 m` 目標 `1.5 m` 近距實測頂點誤差僅 `0.000062 mm`）。
- **離線多域 PBR `.glb` 參考資產倉與 `M5` 異步 `HTTP Range` 流送管線（`2.1b.2a–2.1b.2b`）**：
  - 獨立離線生成器 [`our-gen-unit-assets`](./tools/unit_asset_gen/unit_asset_generator.hpp) 依 [`COMBAT_UNITS_AND_3D_ASSETS.md §4`](../docs/design/COMBAT_UNITS_AND_3D_ASSETS.md) 產出內容尋址 `<sha256>.glb`（支援 `PNG` 與 `KTX2 BasisU`）+ `manifest.sha256`（產品 `app/src/` 零硬編碼模型數據）；
  - [`DiskAssetLruCache`](./app/src/disk_asset_lru_cache.hpp) 物理隔離 `.ourdem` 地形快取，透過流式 `StagingTransaction` 執行全量 FIPS 180-4 `SHA-256` 校驗後原子 `rename`、嚴格 `quota_bytes` 水位 LRU 淘汰與讀取防篡改二次校驗；
  - 符號隔離 [`UnitAssetStreamBridge`](./app/src/unit_asset_stream_bridge.hpp)（位於 `our_cesium_tiles` 內）以 `libcurl` `CURLM*` + `curl_multi_wakeup` 實現 `HTTP 206 Range` / `file://` 分塊流送、100+ 併發單飛去重、`AssetAbortToken` `< 50 ms` 取消，並透過共用 [`filament_mesh_packer`](./app/src/filament_mesh_packer.hpp) 於工作線程解壓 `.glb / KTX2` 並預打包 `SurfaceOrientation` 切線四元數；
  - [`DynamicEntityLayer`](./app/src/dynamic_entity_layer.hpp) 落地 `A0_SymbolOnly -> A1_ProxyBox -> Streaming -> A2_A5_PbrMeshReady / DegradedAlert` 顯式狀態機、同 `glb_asset_hash` 引用計數共享單份 GPU 網格與紋理、跨洲視角跳轉自動 `AbortToken` 取消風暴防護及 `AC-030` 缺失/損壞告警匯總（`2.1b.2c`）。
- **單一 `RmlUi`（`6.2` + FreeType）聲明式聯網態勢與流送 HUD（`2.1a.3` + `2.1b.3`）**：徹底移除 `Dear ImGui`，全體 UI 統一採用 `.rml` + `.rcss` + C++20 [`ViewportHudController`](./app/src/viewport_hud_controller.hpp) / [`ViewportNetworkCoordinator`](./app/src/viewport_network_coordinator.hpp)（`12 Hz` 節流呈現 QUIC 連線健康、四頻時鐘、`A0–A5` 與 `M5` 快取水位、`AC-030` 降級重試告警、暫停/倍速/表現凍幀控制與 `[F]` 單位鎖定跟隨；詳見 [`DESIGN_RATIONALE_AND_VERIFICATION.md §2.4–§2.5`](../docs/architecture/DESIGN_RATIONALE_AND_VERIFICATION.md)）。
- **第三方依賴治理與上游 PR 追蹤**：嚴格維持 100% 原生（Vanilla）零魔改，詳見 [`UPSTREAM_DEPENDENCIES.md`](../docs/UPSTREAM_DEPENDENCIES.md)（含已實證的 `RmlUi 6.2` 裁剪/HiDPI/滾輪問題清冊與上游貢獻建議）及 [`OPERATIONS_AND_CONFIG.md §2.4`](../docs/OPERATIONS_AND_CONFIG.md)。

## 模組目錄結構與共享庫符號隔離邊界

```mermaid
flowchart LR
    subgraph Exe["our-viewport & 9 CTests (our_viewport_core STATIC)"]
        Main["main.cpp / ViewportHudController\n(RmlUi 6.2 + FreeType 2.13.3)"]
        Coord["ViewportNetworkCoordinator\n(Mediator: AOI SyncTier + Lifecycle)"]
        State["ViewportSessionState\n(Four Clocks + 12 Hz UI Throttle)"]
        Globe["PlanetaryGlobeScene + DynamicEntityLayer\n(Filament v1.81.1 Metal/Vulkan + f64 Floating Origin)"]
    end

    subgraph QuicDylib["libour_quic_net (SHARED Allowlist, noexcept AbiStatus)"]
        QuicBridge["QuicSessionBridge + EmbeddedServerProcess\n(ngtcp2 + OpenSSL 3 + Protobuf)"]
    end

    subgraph CesiumDylib["libour_cesium_tiles (SHARED Allowlist, noexcept AbiStatus)"]
        CesiumBridge["CesiumTilesetBridge\n(Cesium Native v0.67.0 3D Tiles 1.1)"]
        M5Bridge["UnitAssetStreamBridge + DiskAssetLruCache\n(libcurl HTTP 206 Range + libktx BasisU + SHA-256)"]
    end

    Main --> Coord
    Main --> Globe
    Coord --> State
    Coord --> QuicBridge
    Coord --> M5Bridge
    State --> QuicBridge
    Globe --> CesiumBridge
    Globe --> M5Bridge
```

- `app/src/`：核心視口、四頻狀態機、`f64` 動態實體層、`M5` 快取/流送橋、QUIC 雙通道橋與 `RmlUi` 控制器（**零硬編碼測試座標或模型數據**）；
- `app/materials/`：跨平台 Filament `.mat` 著色器源碼（構建期由 `matc --platform all` 編譯為含 SPIR-V / MSL / GLSL 的 `.filamat`）；
- `app/ui/`：唯一聲明式 `RmlUi` 介面資產（[diagnostics.rml](./app/ui/diagnostics.rml)、[diagnostics.rcss](./app/ui/diagnostics.rcss)）；
- `app/tests/`：**9 項**無頭離屏像素與網路/混沌自動化 CTest 套件；
- `tools/`：與產品運行時隔離的離線資產生成器（`our-gen-wgs84-tileset` `1:1` WGS84 地球瓦片生成器、`our-gen-unit-assets` 多域內容尋址 PBR `.glb / KTX2` 裝備生成器）；
- `cmake/`：`bootstrap_cesium_native.sh`、`cesium_bridge/`（`our_cesium_tiles` 符號隔離配置）與 `quic_bridge/`（`our_quic_net` 符號隔離配置）。

## 9 項自動化 CTest 驗收矩陣

| CTest 名稱 | 源碼位置 | 核心驗證不變量與測試設計方法 |
|---|---|---|
| `headless_pbr_smoke_test` | [headless_pbr_smoke_test.cpp](./app/tests/headless_pbr_smoke_test.cpp) | Metal/Vulkan 離屏 PBR 高光、太陽旋轉 `180°` 光照響應、`RmlUi` `overflow: hidden` 零溢流（`clipped_bleed == 0`）與非 UI 3D 角落位級零污染 |
| `instanced_csm_quality_test` | [instanced_csm_quality_test.cpp](./app/tests/instanced_csm_quality_test.cpp) | `10,000` 動態實例（`169` 個 `InstanceBuffer` 批次）+ CSM 級聯陰影 + `Low..Ultra` 四檔連續熱切換零閃退與幀率基準 |
| `cesium_globe_tiles_test` | [cesium_globe_tiles_test.cpp](./app/tests/cesium_globe_tiles_test.cpp) | WGS84 往返 `< 1 mm`、`1:1` 橢球 `OGC 3D Tiles 1.1` 多級四叉樹 SSE 細化、晝夜晨昏線亮度比 `> 22:1` 與零 GPU 洩漏 |
| `quic_dual_channel_bridge_test` | [quic_dual_channel_bridge_test.cpp](./app/tests/quic_dual_channel_bridge_test.cpp) | `nm -gU` 零符號外洩、單機自動拉起 `our-server`、篡改 1 nibble TLS 指紋 Fail-Fast 攔截、可靠流 + `56B StateFrame` + 指令往返 |
| `floating_origin_viewport_test` | [floating_origin_viewport_test.cpp](./app/tests/floating_origin_viewport_test.cpp) | 地表 `|ECEF| = 6.37e6 m` 處 `1.5 m` 近距微環繞頂點誤差 `< 0.01 mm`（實測 `0.000062 mm`）、`120 Hz` C0 單調插值、凍幀/斷連零 `state_hash` 污染 |
| `unit_asset_cache_lru_test` | [unit_asset_cache_lru_test.cpp](./app/tests/unit_asset_cache_lru_test.cpp) | 9 類多域 `.glb` `glTF -> FLU` 半尺寸誤差 `<= ±10%`（實測 `0.0%`）、`.ourdem` 物理排斥、超配額 LRU 水位淘汰與單比特篡改攔截 |
| `m5_http_range_stream_test` | [m5_http_range_stream_test.cpp](./app/tests/m5_http_range_stream_test.cpp) | 內建限速/故障 `HTTP 206` 伺服器：8 線程 100 併發單飛去重（僅 1 次下載與 1 次 `KTX2` 解碼）、`AbortToken` `< 50 ms`（實測 `0.01 ms`）取消、`47` 白名單符號校驗 |
| `m5_asset_lod_chaos_test` | [m5_asset_lod_chaos_test.cpp](./app/tests/m5_asset_lod_chaos_test.cpp) | 50% 損壞資產 + 緊配額 + 100 次跨洲跳轉風暴（`660` 次取消）：主線程 `< 0.2 ms`、同型號共享單份 GPU 網格、`AC-030` 負向快取防重試死循環 |
| `viewport_live_session_e2e_test` | [viewport_live_session_e2e_test.cpp](./app/tests/viewport_live_session_e2e_test.cpp) | `--local-mode` / `--faction` 回滾守衛、雙客端同房對齊、`A1 -> PBR .glb` 升級（敵方航跡 `AC-027` 保持 `A1`）、`[F]` 單位連續跟隨、`3D+HUD` 差分像素、`4x/Pause/Freeze` 與強殺服務端 `~1s` `DISCONNECTED` 告警 |

## 構建、自動化測試與運行

```bash
# 1. 配置並編譯 Release 預設（首次配置會自動透過 cmake/bootstrap_cesium_native.sh 構建緩存原廠 Cesium Native v0.67.0）
cmake -S viewport --preset release
cmake --build viewport/build/release -j

# 2. 執行全套 9 項 CTest（含 QUIC 雙通道、f64 Floating Origin、M5 HTTP Range/LRU/Chaos 與實機聯調 E2E 驗收）
ctest --preset release --output-on-failure

# 3. 單機一鍵拉起無頭 our-server 並啟動 3D 聯網戰場態勢視口（Space 暫停、[/] 倍速、P 表現凍幀、F 單位鎖定跟隨、R 想定全覽、F12 面板）
cargo build --release -p our-session-net --bin our-server && \
./viewport/build/release/our-viewport --local-mode --scenario scenarios/joint_sandbox_demo.toml

# 4. 純離線行星級 3D WGS84 地球視口、自定義 3D Tiles 1.1 流送或 10,000 實例 CSM 基準場景
./viewport/build/release/our-viewport
./viewport/build/release/our-viewport --tileset-url https://example.com/tileset.json
./viewport/build/release/our-viewport --scene instanced --benchmark-presets
```
