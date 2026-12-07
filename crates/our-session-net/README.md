# our-session-net (M4a)

OUR 專案的跨進程 QUIC 雙通道房間網路、權限閘門、防洩漏態勢投影與無頭權威服務端（`our-server`）模組。單向依賴 `our-spatial`、`our-schema` 與 `our-sim-kernel`。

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

## 驗證方法

```bash
cargo test -p our-session-net
cargo run -p our-session-net --bin our-server -- --local-mode --scenario scenarios/joint_sandbox_demo.toml
cargo clippy --workspace --all-targets -- -D warnings
```
