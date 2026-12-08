# our-debug-2d (M4b)

OUR 專案的第一期純 Rust `egui` 雙語 2D 戰場態勢調試與可玩沙盤客戶端（`ROADMAP.md §1.3c`）。嚴格遵守**客戶端零世界權威**與**雙進程唯一 QUIC 邏輯鏈路**（單機亦透過子進程拉起無頭 `our-server` 連入，零內核直連後門）。

## 模組結構與核心實現要點

- **`src/state.rs`（無 GUI 依賴純表現層狀態機 `SandboxViewState`）**：
  - 使用複合鍵 `EntityKey { is_track: bool, id: u64 }` 徹底隔離己方真實 `EntityId` 與陣營私有 `TrackId`；
  - 分離後台實時收包狀態 `live`、伺服器獨立回放流 `replay`（`is_replay_frame = true`）與本地只讀定格快照 `frozen_snapshot`（優先級 `frozen > replay > live`），自動索引防洩漏戰術章節里程碑 `ChapterMilestone` 並記錄在線分叉結果 `ForkRoomNotice`；
  - 維護 `ViewBookmark` 視角書籤棧（支撐「警報→下鑽→接管→返回」閉環）、顯式三通道 `CoverageMerge` 圖層開關、`> 2.0x` 高倍速搖桿接管回退守衛（`takeover_requires_speed_fallback`），並對高頻 `missing_dem_tile` 執行原地時間戳更新去重，防止淹沒真實戰術警報。
- **`src/session.rs`（異步 QUIC 雙工橋 `DebugSessionBridge`）**：
  - 獨立網路線程同時消費可靠 Protobuf 流與不可靠 56B `StateFrame` 數據報；
  - 內置 **`500 ms` 自動 `LeaseHeartbeatReq` 保活定時器**，確保操作員觀察介面期間已持有的 `ControlSlot` 租約不被服務端超時回收，並透過 `oneshot` 信號優雅關閉連接。
- **`src/i18n.rs`（跨語言 `.toml` 雙語包與系統 CJK 字型掛載）**：
  - 載入 [locales/zh-TW.toml](../../locales/zh-TW.toml) 與 [locales/en-US.toml](../../locales/en-US.toml)，啟動時強制執行鍵集合與 `{placeholder}` 100% 對等 Fail-Fast 校驗；
  - 自動探測掛載 macOS / Linux / Windows 原生漢字字型（支援 `--font` 覆蓋），根除中文豆腐塊且無需向倉庫提交大體積字型檔。
- **`src/symbology.rs` & `src/canvas.rs`（組合式 APP-6 軍標與 `Floating Origin ENU` 戰術畫布）**：
  - 先在 CPU 以 `f64` 計算 `LocalEnuFrame` 東北偏移再投影至螢幕像素（`CanvasProjection`），支持滾輪縮放、拖拽漫遊、`Strategic` 集群點擊下鑽、左鍵選取（自動跳過在艙子機）與右鍵保留單位海拔下發 `MoveWaypoints`；
  - 動態合成敵我框型、空地海符號、十級編制星杠、`Actual` 實線 vs `Observed` 虛線 + `ImpactZone` 誤差橢圓、`Historical` 半透明殘影、斷鏈紅 `X`、控制槽徽標與 `CoverageMerge` 外環/盲區孔洞環。
- **`src/app.rs` & `src/main.rs`（零硬編碼四分欄交互介面）**：
  - 頂部會話/倍速/`繁中 | EN` 即時熱切換/只讀凍幀（4px 琥珀色防呆邊框）/四級 `SyncTier` / 書籤返回欄；底部 `ANALYSIS` 席位專屬 **`ReplayTime` 時間軸拖動滑桿（`0x/1x/4x/16x` + 4px 青色回看邊框 + 只讀指令防呆）、章節一鍵跳轉、`⑂ Fork` 分叉與一鍵連入分叉房間欄**（跨 `--local-mode` 自動移交內嵌服務端進程生命週期，見 [tests/replay_and_fork_1_4a2.rs](tests/replay_and_fork_1_4a2.rs)）；左側圖層與警報下鑽流；右側檢查器、`flight_primary` 接管與 `W/A/S/D` 操控、姿態/EMCON/任務動詞、航跡作用器指派，以及根據載入想定 `CatalogRegistry` 100% 動態生成的導演造兵與電磁壓制面板。

## 啟動與驗證方法

```bash
# 執行全部無頭與端到端閉環測試（含雙語對等、心跳續租、干擾斷鏈降級與多通道打擊閉環）
cargo test -p our-debug-2d

# 構建服務端並打開開箱演示想定桌面沙盤
cargo build -p our-session-net --bin our-server && \
cargo run -p our-debug-2d -- --local-mode --scenario scenarios/joint_sandbox_demo.toml
```
