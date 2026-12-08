# our-session-net (M4a)

OUR 專案的跨進程 QUIC 雙通道房間網路、權限閘門、防洩漏態勢投影、多席位獨立 `ReplayTime` / 在線 `Fork` 與無頭權威服務端（`our-server`）模組。單向依賴 `our-spatial`、`our-schema`、`our-sim-kernel` 與 `our-replay-sdk`。

## 職責邊界與核心實現要點

1. **雙通道混合線協議編解碼（節點 `1.3a`：`src/state_frame.rs`, `src/wire.rs`, `src/transport.rs`）**：
   - 可靠有序 QUIC `BiStream` 承載長度前綴 Protobuf（握手、訂閱、`CommandEnvelope`、`ObservedSnapshotBatch`、`TacticalGraphicBatch`、`FactEventBatch`、`ControlLeaseAck`）；
   - 不可靠低延遲 QUIC `Datagram` 承載固定小端 24B 幀頭 + 56B `UnitMotionRecord` / `ClusterMotionRecord` 緊湊運動幀（單包 `<= 1,144 B` 免分片、亂序舊幀直接丟棄零隊頭阻塞）；
   - 通過 [tests/cross_lang_golden.rs](tests/cross_lang_golden.rs) 完成 **Rust / C++20 / Python 三語言黃金字節零差異對拍**。
2. **8 維正交權限與令牌鑒權閘門（節點 `1.3b.1`：`src/auth.rs`）**：
   - 服務端絕不採信客戶端自稱身份，僅依 `RoomAuthConfig` 令牌表解析 `(FactionId, PermissionMask)`（`observation / interaction / control / authoring / publishing / directing / analysis / administration`）；
   - 單一閘門校驗每條指令的權限掩碼與目標實體/組織陣營歸屬，越權請求立即攔截並計入 `rejected_unauthorized_cmds`。
3. **四層 `SyncTier` 訂閱裁剪、`AC-027` 零洩漏投影與 `CoverageMerge`（節點 `1.3b.2`, `1.3c.1`：`src/projection.rs`）**：
   - `S_SIM` 線程零網路鎖導出每拍 `TickProjectionData`；`S_NET` 異步任務按客戶端 `(FactionId, PermissionMask, SyncTier, focus_region, visible_layer_ids)` 獨立裁剪下發，並在網路線程執行 `union_coverages_to_ecef` 多邊形布爾聯集（絕不阻塞內核步進）；
   - 敵方與未識別目標強制經陣營隔離 `TrackTable` 投影，僅下發單調 `TrackId`、估計座標與 `ImpactZone` 誤差橢圓，**零字節洩漏真實 `EntityId` 與精確真值**（由 [tests/anti_leakage_1_3b2.rs](tests/anti_leakage_1_3b2.rs) 原始報文字節掃描驗證）。
4. **`ControlSlot` 並發互斥、背壓 `Snapshot Resync` 與弱網高並發韌性（節點 `1.3b.3`, `1.3b.4`：`src/server.rs`）**：
   - 斷線與心跳逾時自動釋放所持全部租約；當慢速客戶端可靠流發送緩衝超過 `stream_outbox_capacity` 時，主動清空積壓佇列並排入全量快照重同步（`stream_resync_count`），絕不拖慢房間時鐘與健康客戶端；
   - 通過 `1 Host + 16 Guest`、`5%` 雙向丟包 + `80 ms` 抖動 + 強殺重連壓測（[tests/stress_16_guests_1_3b4.rs](tests/stress_16_guests_1_3b4.rs)）。
5. **單機自動拉起與專屬房統一宿主（`src/bin/our-server.rs`, `src/client.rs`, `src/config.rs`, `src/telemetry.rs`）**：
   - 支持 `--local-mode`（`EmbeddedServerHandle` 迴環自動拉起 + 臨時自簽證書 SHA-256 釘死）與 `--config server.toml` 專屬 PEM 房；`OurServer::start_scenario` 在 `tick = 0` 原生完成想定 `[[initial_entities]]` 開局部署，並暴露 `/health` 與 `/metrics` HTTP 觀測端點。
6. **導演干預 `Stage 1` 入列、C2 反饋凍結與審計防洩漏過濾（節點 `1.4a.0`, `1.4a.0b`：`src/server.rs`, `src/projection.rs`）**：
   - 嚴格以 `#[serde(deny_unknown_fields)]` 強類型解析 6 類 `DirectorInterventionCmd` 並轉換為內核 `Stage 1` `KernelCommand` 入列（杜絕場外直接改寫 ECS）；`FactPayload::DirectorAudit` 僅對 `PermissionMask::DIRECTING` 白方席位放行，對紅藍參演端零洩漏跨陣營真實 `EntityId` 與導調理由（[tests/director_stage1_audit_1_4a0.rs](tests/director_stage1_audit_1_4a0.rs)）；
   - 對失聯或無線電靜默（`LinkState::Lost` / `EMCON_ALPHA / BRAVO`）之遠程友軍，非白方席位停止下發高頻 `StateFrame`、實時感測覆蓋圈與本機戰損/狀態 `FactEvent`，改由內核 `last_c2_reports` 投影凍結之最後已知座標與擴張誤差圓（`InfoKind::Estimated / Historical`）。
7. **離線於主循環的多席位獨立 `ReplayTime` 回看與在線 `Fork` 隔離房間孵化（節點 `1.4a.2`：`src/server.rs`, `src/projection.rs`）**：
   - `S_SIM` 每拍以 `Arc` 引用計數零深拷貝更新 `RollingReplayBuffer`，所有歷史快照重建、`0x..16x+` 獨立 `ReplayCursor` 步進與防洩漏投影全部在獨立 `S_REPLAY` 任務執行，對實時主循環 `S_SIM` 零阻塞（驗證 `AC-023`）；
   - 回看席位（需 `PermissionMask::ANALYSIS`）接收帶 `is_replay_frame = true` / `is_replay_stream = true` 標記且同樣經 `AC-027` 陣營迷霧裁剪之歷史態勢流，期間自動釋放所持實時搖桿租約並攔截誤發之實時戰術指令；`enter_replay = false` 一鍵切回實時流；
   - `ForkSessionReq` 透過統一入口 `OurServer::start_from_world` 在新臨時端口孵化完全隔離之新房間實例（上限 `MAX_FORKED_SESSIONS = 16`，隨父房間優雅關閉），並透過 `ForkSessionAck` 返回 `quic_addr`、`cert_sha256` 與 32B `state_hash`（驗證 `AC-024`，見 [tests/quic_replay_and_fork_1_4a2.rs](tests/quic_replay_and_fork_1_4a2.rs)）。
8. **`OnboardAI` 與 `SimulatedOperatorAI` 雙物理/感知邊界隔離（節點 `1.4b.0`：`src/wire.rs`, `src/auth.rs`, `src/projection.rs`, `src/server.rs`）**：
   - 握手嚴格區分 `ClientSessionRole::{HumanRemote, SimulatedOperatorAi, OnboardAi}`，並對自動化 Agent 會話強制執行最小特權掩碼 `PermissionMask::AGENT_MAX`（剝離 `DIRECTING / ANALYSIS / ADMINISTRATION`）；
   - `OnboardAi` 採用與 `SimulatedOperatorAi` 同構的線協議訊息，但在服務端映射至機載槽位原語與航電匯流排直通執行，下行態勢嚴格裁剪為「僅本機自身慣導感知狀態 + 本機感測器直瞄接觸（房間私密鹽值不透明 `track_id`）」且阻塞 `2s` 或斷連時對房間時鐘零影響並自動降級 `ScriptedBot`（見 [tests/onboard_vs_operator_ai_1_4b0.rs](tests/onboard_vs_operator_ai_1_4b0.rs)）。

## 驗證方法

```bash
cargo test -p our-session-net
cargo run -p our-session-net --bin our-server -- --local-mode --scenario scenarios/joint_sandbox_demo.toml
cargo clippy --workspace --all-targets -- -D warnings
```
