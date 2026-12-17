# OUR 部署、配置、運維與命令行使用規範

本文件記錄系統的**運行拓撲、配置文件範本、CLI 工具鏈使用手冊、雙語包與字型運維、雙軌緩存治理、可觀測性指標以及工程進度交接快照**。

> 關聯規範：[ARCHITECTURE.md](architecture/ARCHITECTURE.md)、[SCENARIO_AND_DIRECTOR_OPS.md](SCENARIO_AND_DIRECTOR_OPS.md)、[TERMINOLOGY_ZH_TW.md](design/TERMINOLOGY_ZH_TW.md)。

---

## 一、部署與運行拓撲

系統採用統一 C/S 雙進程架構，單機與聯網共用**唯一邏輯鏈路**：

1. **單機推演模式（Local Auto-Launch）**：
   - 用戶啟動桌面客戶端 `our-debug-2d --local-mode --scenario scenarios/joint_sandbox_demo.toml`（或第二期 `our-viewport`）；
   - 客戶端自動查找同級目錄下的無頭 `our-server` 二進位，拉起子進程 `--local-mode`（綁定隨機迴環端口、生成臨時自簽 TLS 證書並校驗 SHA-256 指紋），經本地 QUIC 雙通道連入。
2. **局域網 / 專屬伺服器房間模式（Dedicated Room Server）**：
   - 運維或導調人員獨立運行 `our-server --config config/server.example.toml --scenario scenarios/joint_sandbox_demo.toml`；
   - 各席位客戶端憑分配的 `auth_token` 與證書指紋（`--cert-sha256`）或 CA 根證書（`--ca-pem`）連入同一房間。
3. **外部 AI 策略接入拓撲**：
   - 外部策略進程（Python / Rust）透過 QUIC 連入 `our-server`，以 `OnboardAI` 或 `SimulatedOperatorAI` 身份綁定授權單位的 `ControlSlot`（物理隔離，嚴禁接入任何 MAVLink 硬體協議）。

---

## 二、命令行工具鏈完整使用手冊（CLI Reference）

### 2.1 開放目錄與想定靜態校驗器 `our-schema-check`
```bash
# 校驗單個或多個目錄/想定文件，並打印所有模板與目錄的規範化 SHA-256 指紋
cargo run -p our-schema --bin our-schema-check -- --print-hashes \
  crates/our-schema/examples/starter_catalog.toml \
  scenarios/joint_sandbox_demo.toml
```
- 遇到缺欄位、未知鍵（`deny_unknown_fields`）、非法組件組合、組織環路、懸空模板引用或 SHA-256 不符，立即打印精確錯誤並以非 `0` 狀態碼退出（Fail-Fast）。

### 2.2 權威無頭房間服務端 `our-server`
```bash
# 1. 本地單機自動拉起模式（stdout 首行立即輸出 ServerReadyInfo JSON）
cargo run -p our-session-net --bin our-server -- \
  --local-mode \
  --scenario scenarios/joint_sandbox_demo.toml

# 2. 專屬伺服器配置模式（支持覆蓋綁定地址與監控地址）
cargo run -p our-session-net --bin our-server -- \
  --config config/server.example.toml \
  --scenario scenarios/joint_sandbox_demo.toml \
  --bind 0.0.0.0:7443 \
  --metrics-bind 127.0.0.1:9100
```

### 2.3 純 Rust 2D 戰場態勢沙盤客戶端 `our-debug-2d`
```bash
# 先確保同 profile 下已構建同級目錄的 our-server 二進位，再啟動開箱演示想定（默認繁中介面）
cargo build -p our-session-net --bin our-server && \
cargo run -p our-debug-2d -- \
  --local-mode \
  --scenario scenarios/joint_sandbox_demo.toml \
  --lang zh-TW

# 連入遠端專屬房間（憑證書 SHA-256 指紋與席位 Token）
cargo run -p our-debug-2d -- \
  --connect 192.168.1.10:7443 \
  --token replace-me-blue-commander \
  --cert-sha256 <64位十六進制證書指紋> \
  --scenario scenarios/joint_sandbox_demo.toml \
  --lang en-US
```
- **可選參數**：
  - `--lang <zh-TW|en-US>`：啟動介面語言（運行期亦可在頂部欄一鍵點擊 `繁中 | EN` 即時熱切換）；
  - `--font <path.ttf/.ttc>`：顯式指定自定義中文字型路徑（未指定時自動探測 macOS / Linux / Windows 系統原生漢字字型）；
  - `--lat <deg> --lon <deg> [--extent-km <km>]`：覆蓋想定預設初始鏡頭錨點與視界半徑。

### 2.4 C++20 3D 表現視口 `our-viewport` 與離線資產工具鏈（`our-gen-wgs84-tileset` / `our-gen-unit-assets`）

```bash
# 1. 拉取並緩存原廠 Cesium Native v0.67.0 + vcpkg 依賴（支持系統代理與企業自簽 CA）
#    （正常 cmake -S viewport --preset ... 時會自動觸發，無需手動重複執行）
CURL_CA_BUNDLE=/etc/ssl/cert.pem ./viewport/cmake/bootstrap_cesium_native.sh

# 2. 使用統一 LLVM / Clang 工具鏈配置並編譯（自動生成 build/compile_commands.json 供 clangd）
cmake -S viewport --preset release
cmake --build --preset release -j

# 3. 執行全套 9 項無頭離屏 CTest 驗證套件（debug / release 雙預設皆可）
ctest --preset release --output-on-failure

# 4. 單機一鍵自動拉起無頭 our-server 並啟動 3D 聯網戰場態勢視口（含 M5 PBR .glb 自動升級與 RmlUi HUD）
cargo build --release -p our-session-net --bin our-server && \
./viewport/build/release/our-viewport \
  --local-mode \
  --scenario scenarios/joint_sandbox_demo.toml

# 5. 連入遠端專屬房間（強制 SHA-256 指紋釘扎或 CA PEM 驗簽，支援自定義 M5 資產 HTTP Range 服務端點）
./viewport/build/release/our-viewport \
  --connect 192.168.1.10:7443 \
  --token replace-me-blue-commander \
  --cert-sha256 <64位十六進制證書指紋> \
  --asset-base-url https://assets.example.org/v1 \
  --asset-cache-dir ~/.cache/our/m5_unit_assets \
  --asset-cache-quota-mb 512

# 6. 離線批量生成內容尋址多域 PBR .glb 資產倉（支援 png 或 ktx2 UASTC BasisU 壓縮紋理，用於部署至靜態 HTTP Range / CDN）
./viewport/build/release/cmake/cesium_bridge/our-gen-unit-assets \
  --output-dir ./dist/m5_assets_v1 \
  --texture-format ktx2

# 7. 純離線 WGS84 3D 地球漫遊、自定義 3D Tiles 1.1 流送或萬級 CSM 四檔基準測試
./viewport/build/release/our-viewport
./viewport/build/release/our-viewport --tileset-url https://example.com/tileset.json --quality ultra
./viewport/build/release/our-viewport --scene instanced --benchmark-presets --headless-frames 1
```

- **`our-viewport` CLI 參數與 Fail-Fast 交叉約束表**：

| 參數類別 | 參數名 | 說明與 Fail-Fast 校驗規則 |
|---|---|---|
| **單機自動拉起** | `--local-mode` [`--server-bin <path>`] [`--scenario <path.toml>`] | 自動定位最新構建之無頭 `our-server`，綁定隨機 `127.0.0.1:0` 端口並以臨時自簽 TLS 1.3 DER SHA-256 指紋釘扎連入；與 `--connect` / `--cert-sha256` / `--ca-pem` 互斥（誤混立即 Fail-Fast）。 |
| **遠端專屬房間** | `--connect <host:port>` (`--cert-sha256 <64-hex>` \| `--ca-pem <path>`) [`--server-name <sni>`] | 連入獨立運行的 `our-server`（必須且僅能指定一種 TLS 1.3 信任根，嚴禁明文或跳過驗簽）；想定與模板由遠端伺服器權威下發，誤傳 `--scenario` / `--server-bin` 立即 Fail-Fast。 |
| **席位認證校驗** | [`--token <auth_token>`] [`--faction <id>`] | `--token` 提交至服務端決定席位陣營與 `PermissionMask`；若顯式指定 `--faction <id>` 且與 `ServerWelcome.faction_id` 不符，立即 Fail-Fast 斷連回滾。 |
| **M5 單體資產流送** | [`--asset-base-url <http(s)://...\|file://...\|dir>`] [`--asset-cache-dir <dir>`] [`--asset-cache-quota-mb <mb>`] | 指定內容尋址 `<sha256>.glb` 服務端點（需支援 `HTTP 206 Range` 或本地目錄；未指定時預設指向編譯期生成的離線參考資產倉）；磁碟快取目錄嚴禁包含或指向 `.ourdem` 地形快取。 |
| **3D 地形與渲染** | [`--tileset-url <url\|path>`] [`--ion-asset <id> --ion-token <tok>`] [`--max-sse <px>`] [`--quality low\|medium\|high\|ultra`] [`--backend default\|metal\|vulkan\|opengl`] | 配置全球 `OGC 3D Tiles 1.1` 數據源（預設載入 `1:1` WGS84 離線參考地球）、SSE 細化閾值與四檔 PBR/CSM 畫質預設。 |
| **無頭測試與基準** | [`--headless-frames <N>`] [`--dump-ppm <file.ppm>`] [`--max-frames <N>`] [`--scene globe\|instanced\|calibration`] [`--benchmark-presets`] | 用於 CI 無頭離屏渲染、像素快照匯出與萬級實例化 CSM 四檔基準評測。 |

- **Windows / macOS / Linux 統一開發工具鏈建議（Antigravity / VS Code）**：
  - 三端統一採用 **LLVM (`clang++` + `clangd` + `lldb`) + `CMake Presets` + `Ninja`**（macOS 直接複用 AppleClang/Xcode + Homebrew `cmake`/`ninja`；Windows 推薦安裝 LLVM + Ninja + Visual Studio Windows SDK 頭文件庫；Linux 直接安裝 `clang`、`lld`、`ninja-build`），配合倉庫根目錄 `.clangd` 與自動導出的 `compile_commands.json`，即可獲得跨平台一致的靜態分析與調試體驗。
- **代理與證書環境變數**：[bootstrap_cesium_native.sh](../viewport/cmake/bootstrap_cesium_native.sh) 已透傳 `CURL_CA_BUNDLE`、`SSL_CERT_FILE`、`GIT_SSL_CAINFO`、`HTTP_PROXY` 與 `HTTPS_PROXY` 給 `vcpkg` 與系統 `curl`。

---

## 三、服務端配置文件規範（[config/server.example.toml](../config/server.example.toml)）

```toml
[network]
bind_addr = "0.0.0.0:7443"
max_clients = 64
ephemeral_self_signed = true
# tls_cert_path = "/etc/our/cert.pem"
# tls_key_path = "/etc/our/key.pem"
stream_outbox_capacity = 256

[simulation]
fixed_dt_ms = 50
max_requested_speed = 60.0
adaptive_speed_throttle = true
default_pause_on_start = false
lease_timeout_ticks = 40               # 40 ticks * 50ms = 2.0s 控制租約心跳超時窗口

[terrain_and_assets]
dem_cache_dir = "~/.cache/our/dem"
dem_cache_quota_mb = 4096
asset_registry_urls = ["https://assets.ourmetas.org/v1"]

[replay]
enable_rolling_buffer = true
rolling_window_minutes = 60
snapshot_interval_ticks = 200
replay_output_dir = "./replays"

[observability]
log_level = "info"
metrics_listen_addr = "127.0.0.1:9100" # 提供 HTTP GET /health 與 /metrics
audit_director_events = true

[auth]
local_open_host = false                # 專屬房設為 false 並啟用下方 tokens 映射
allow_anonymous_observer = true        # 是否允許空 token 僅以只讀觀察權限連入

[auth.tokens.replace-me-blue-commander]
faction_id = 1
permissions = ["observation", "interaction", "control", "analysis"]

[auth.tokens.replace-me-excon-director]
faction_id = 1
permissions = ["observation", "interaction", "control", "directing", "analysis", "administration"]
```

---

## 四、緩存治理、本地化與可觀測性準則

1. **雙軌緩存隔離與完整性校驗**：服務端 `dem_cache_dir`（`.ourdem` 地形瓦片）與客戶端 `asset_cache` 嚴格物理分離；所有載入文件強制校驗 SHA-256，損壞文件立即 Fail-Fast 拒絕並觸發 `AC-030` 顯式告警。
2. **雙語包對等校驗**：修改 [locales/zh-TW.toml](../locales/zh-TW.toml) 或 [locales/en-US.toml](../locales/en-US.toml) 時，必須保持兩文件鍵集合與 `{placeholder}` 變數名 100% 一致，否則啟動與 CI 測試將立即報錯攔截。
3. **實時遙測端點（`metrics_listen_addr`）**：
   - `GET /health`：返回 JSON 健康狀態與當前 `tick`；
   - `GET /metrics`：暴露 `current_tick`、`entity_count`、`requested_speed`、`actual_speed`、`sim_tick_duration_p99_ms`、`active_clients`、`active_control_leases`、`datagram_dropped_count`、`stream_resync_count`、`comms_link_loss_fallbacks` 與 `rejected_unauthorized_cmds`。

---

## 五、開發環境工具鏈與交接狀態快照（Handoff Snapshot）

1. **主開發機環境實證狀態（macOS `Darwin arm64`）**：
   - 已就緒並通過全量實測：`rustc 1.100.1`、`cargo 1.100.1`、`protoc`、`clang++`（C++20）、`cmake 4.3.2`、`python3`。
2. **當前工程進度定位**：
   - **第一期全線（`1.1a`–`1.4b`：`our-spatial`、`our-schema`、`our-sim-kernel`、`our-session-net`、`our-replay-sdk`、`our-agent-sdk`、`our-debug-2d` 與 Python QUIC SDK）**、**第二期 `2.1a.0–2.1a.3`（`Filament` 跨平台 PBR、萬級實例化 CSM 四檔熱切換、`Cesium Native -> Filament` 符號隔離 WGS84 `3D Tiles 1.1` 行星視口與單一 `RmlUi` 聲明式 HUD 全面替代 `Dear ImGui`）** 及 **第二期 `2.1b.0–2.1b.3`（符號隔離 `our_quic_net` 雙通道客戶端、四頻解耦 `ViewportSessionState`、`CPU f64 Floating Origin` 動態實體層、`M5` 異步 `HTTP Range` + `DiskAssetLruCache` + `A0–A5` PBR `.glb` 惰性流送與單一 `RmlUi` 聯網態勢 HUD）** 均已完成實作並通過自動化測試驗收。
   - **下一步待推進階段**：**第二期 → 階段 `2.2`（多域戰鬥單位體系、`WRA` 條令、3D 戰場「表演」與外置攝像頭接管）**。
