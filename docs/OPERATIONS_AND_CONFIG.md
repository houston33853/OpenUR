# OUR 部署、配置、運維與使用規範

本文件記錄系統的**運行拓撲、配置文件範本、本地/聯機啟動方式、資源緩存運維與可觀測性設計**，確保開發、測試、部署與社區使用有一致的操作規範。

---

## 一、部署與運行拓撲

系統採用統一 C/S 運行架構，支援三種運行方式（邏輯鏈路完全一致）：

1. **單機推演模式（Embedded Host）**：
   - 用戶啟動桌面客戶端 `our-viewport`（或開發期 `our-debug-2d`）；
   - 客戶端自動在本地拉起子進程 `our-server --bind 127.0.0.1:0 --local-mode`（使用臨時自簽名證書指紋綁定，無需手動配置 TLS 證書），並經本地迴環 QUIC 連入。
2. **局域網 / 專屬伺服器房間模式（Dedicated Room Server）**：
   - 房主或運維人員獨立運行 `our-server --config server.toml --scenario <scenario_manifest.toml>`；
   - 支援在單一物理機上啟動多個隔離的會話實例（`Session Instance`），共享唯讀資產緩存目錄。
3. **外部 AI 策略接入拓撲**：
   - 外部策略進程（Python / Rust / C++）透過 gRPC / 本地 IPC / QUIC 連入 `our-server`，以 `OnboardAI` 或 `SimulatedOperatorAI` 身份綁定授權單位的 `ControlSlot`；
   - 或以獨立 `.wasm` 模塊掛載至 `our-server` 進程內的 `wasmtime` 沙箱執行。

---

## 二、配置文件規範與範本

### 2.1 服務端配置範本（`config/server.example.toml`）

```toml
[network]
bind_addr = "0.0.0.0:7443"
max_clients = 64
# 公網部署須指定有效證書；local/LAN 測試可用 ephemeral_self_signed = true
ephemeral_self_signed = true
# tls_cert_path = "/etc/our/cert.pem"
# tls_key_path = "/etc/our/key.pem"

[simulation]
# 固定邏輯微步長（毫秒），運行期不可更改，保障 1x 與 Nx 快進結果 100% 一致
fixed_dt_ms = 50
max_requested_speed = 60.0
# 當單步計算超時觸及 CPU 天花板時自動降速但絕不丟步
adaptive_speed_throttle = true
default_pause_on_start = false

[terrain_and_assets]
# 權威輕量 DEM 瓦片源（支援本地目錄或遠程 HTTP Range 倉庫）
dem_cache_dir = "~/.cache/our/dem"
dem_cache_quota_mb = 4096
# 遠程內容包與資產鏡像源（缺失時自動降級 A0/A1 並報警）
asset_registry_urls = ["https://assets.ourmetas.org/v1"]

[replay]
enable_rolling_buffer = true
rolling_window_minutes = 60
snapshot_interval_ticks = 200          # 每 10 秒（50ms * 200）生成一次檢查點快照
replay_output_dir = "./replays"

[observability]
log_level = "info"                     # trace | debug | info | warn | error
metrics_listen_addr = "127.0.0.1:9100" # 暴露 Prometheus / JSON 健康指標
audit_director_events = true           # 強制獨立審計日誌記錄所有導演干預與 IHL 事件
```

### 2.2 客戶端視口配置範本（`config/client.example.toml`）

```toml
[connection]
# "local" 表示自動拉起本地無頭 our-server；"remote" 連入指定位址
mode = "local"
remote_addr = "127.0.0.1:7443"

[rendering]
backend = "auto"                       # macOS -> metal; Linux/Win -> vulkan (Google Filament)
quality_preset = "high"                # low | medium | high | ultra
max_fps = 120
enable_csm_shadows = true
default_display_mode = "hybrid"        # realistic | miniature | symbolic | hybrid | abstract

[symbology]
default_pack = "builtin://mil-std-2525-neutral"
merge_overlapping_coverage = true      # 啟用火力/感知/干擾範圍合併

[asset_cache]
cache_dir = "~/.cache/our/assets"
tile_cache_sqlite = "~/.cache/our/cesium_tiles.sqlite"
max_disk_quota_mb = 16384
max_concurrent_downloads = 8
```

---

## 三、資產、地形與緩存運維準則

1. **雙軌緩存隔離**：
   - 服務端 `dem_cache_dir` 僅存放權威高程/海深/地物柵格數據，供 `query_env` 與 LOS 使用；
   - 客戶端 `asset_cache` 存放單體 `glTF 2.0 + KTX2` 模型、`SymbologyPack` 及 Cesium `3D Tiles` SQLite 緩存，嚴禁與服務端混合寫入同一緩存庫。
2. **內容尋址完整性校驗**：
   - 任何遠程拉取或手動放入本地目錄的模板包與 3D 資產，加載前必須經過 SHA-256 校驗；校驗不通過一律 **Fail-Fast 拒絕載入並向上層發送資產異常提示（`AC-030`）**，自動回退至 `A0（軍標符號）/ A1（代理幾何盒）`，禁止靜默使用損壞文件。
3. **無靜默降級配置檢查**：
   - 啟動時若 `server.toml` 存在非法參數（如 `fixed_dt_ms <= 0` 或不存在的證書路徑），進程必須立即打印精確錯誤並以非零退出碼退出（Fail-Fast），禁止靜默回退為隱藏默認值掩蓋運維故障。

---

## 四、可觀測性與關鍵運行指標（Observability）

系統運行期間必須實時輸出並可採集以下關鍵遙測指標：

| 指標類別 | 關鍵指標名稱 | 運維告警意義 |
|---|---|---|
| **內核算力與時鐘** | `sim_tick_duration_p99_ms`、`actual_speed / requested_speed` | 評估單步是否觸及 CPU 天花板、高倍速是否發生自適應降速。 |
| **網路與背壓** | `quic_rtt_ms`、`datagram_dropped_count`、`stream_resync_count` | 識別客戶端網路擁塞與強制快照重同步頻率。 |
| **控制與安全** | `active_control_leases`、`comms_link_loss_fallbacks`、`rejected_unauthorized_cmds` | 監控槽位接管衝突、斷鏈自動降級次數與越權請求攔截。 |
| **資產與流送** | `asset_cache_usage_bytes`、`asset_fallback_a0_a1_count`、`aborted_requests_total` | 監控磁碟配額水位、缺失資產降級數量與跨洲跳轉取消效能。 |
| **審計追蹤** | `DirectorIntervention` 與 `IHL` 相關 `FactEvent` 獨立日誌流 | 確保演練復盤中所有導演人為干預與合規事件 100% 可追溯。 |

---

## 五、開發環境工具鏈與交接狀態快照（Handoff Snapshot）

1. **主開發機環境實證狀態（macOS `Darwin arm64`）**：
   - 已就緒：`clang++`、`cmake 4.3.2`、`python3`、`uv`。
   - **動工前待補裝**：`rustup`（`rustc` / `cargo`）與 `protobuf`（`protoc`）；進入第二期 3D 視口時再按需構建 `Cesium Native` 與 `Google Filament`。
2. **當前工程進度定位**：
   - 全系統**需求規格、純策劃腦圖、多戰爭層級 UX、通信與信息戰專題、靜態類圖與數據結構、動態流水線時序、運維配置、跨進程 `proto/` 契約及三期可驗收路線圖**已全部落盤並交叉對齊；
   - **尚未生成任何 Rust / C++ 源碼**；新會話啟動後，待用戶拍板開工即可直接從 [ROADMAP.md 第一期階段 1.1](ROADMAP.md#階段-11空間數學基元與權威地形通視驗證) 啟動。
