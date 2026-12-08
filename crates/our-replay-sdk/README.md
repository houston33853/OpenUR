# `our-replay-sdk`（M7：滾動檢查點環形緩衝、獨立 `ReplayTime` 回放游標與時間旅行 `Fork` 內核）

`our-replay-sdk` 實現 [DOMAIN_AND_DATA_MODEL.md §3.5](../../docs/architecture/DOMAIN_AND_DATA_MODEL.md)、[DYNAMIC_ARCHITECTURE.md §3.4](../../docs/architecture/DYNAMIC_ARCHITECTURE.md) 與 [ROADMAP.md §1.4a.1](../../docs/architecture/ROADMAP.md) 規定的**確定性滾動重播緩衝區（`RollingReplayBuffer`）、只讀 `ReplayTime` 播放游標（`ReplayCursor`）、戰術章節索引與無污染分支推演（`Fork`）**。

---

## 核心職責與結構

1. **`RollingReplayBuffer`（[src/buffer.rs](src/buffer.rs)）**：
   - **分段對齊有界滑動窗口**：以定間隔 `OURSNAP1` 規範化二進位 `WorldSnapshot` 檢查點環（預設每 `100 ticks` / `5s` 一幀）搭配嚴格連續的每步 `ReplayTickRecord`（`tick`、`state_hash`、`committed_inputs`、`FactEvent`），預設覆蓋最近 `15 分鐘`（`18,000 ticks`）並受 `max_memory_bytes`（預設 `256 MiB`）硬性記憶體配額保護。
   - **整段原子淘汰（Segment-Aligned Eviction）**：當超出時間窗口或記憶體配額時，一律按最舊檢查點區段 `[C_0 .. C_1)` 原子淘汰快照與對應歷史幀記錄，確保窗口 `[earliest_tick()..=latest_tick()]` 內任意歷史 `tick` 100% 可精確重建，絕不產生孤立斷裂輸入流。
   - **自校驗重建與時間旅行 `Fork`**：
     - `reconstruct_world_at(target_tick, ...)`：以 `O(log C)` 二分定位最近前置檢查點 `K <= target_tick`，還原 `SimWorld` 並順序注入 `committed_inputs(K+1..=target_tick)`（含玩家指令、在途衛通/水聲封包與 `Stage 1` 導演干預），每推進一步均強制校驗 `state_hash` 與 `FactEvent` 流與原始時間線 100% 逐位一致（`DeterminismDivergence` / `EventStreamDivergence` Fail-Fast）。
     - `fork_world_at(fork_tick, ...)`：從任意歷史時刻孵化完全隔離的獨立 `SimWorld` 實例供「假設推演（What-if Branching）」注入差異化指令，對原實時世界與緩衝區零共享可變狀態、零污染。
   - **戰術章節索引（`chapter_marks()`）**：自動提取窗口內的導演干預（`DirectorAudit`）、戰損/摧毀（`EntityDamaged`）、通信中斷（`CommsLinkLost`）、控制權降級（`ControlLeaseFallback`）與 `IhlAuditAlert` 里程碑，支撐時間軸一鍵章節跳轉。

2. **`ReplayCursor`（[src/cursor.rs](src/cursor.rs)）**：
   - 封裝單一觀察者/指揮席位的獨立只讀 `ReplayTime` 播放頭（自有 `replay_speed` 倍速與暫停態，與房間全域 `SimulationTime` 完全解耦）。
   - **智慧增量快進與跨段跳轉（`seek_to_tick`）**：同一檢查點區段內正向拖動或 `1x..60x` 連續播放時直接增量步進（零快照反序列化開銷）；反向回退或跨檢查點大幅跳轉時自動切換至最近前置檢查點重建。
   - **窗口滑動自動夾逼（`clamp_to_window`）** 與 **`O(1)` 原地分支（`fork_here`）**。

---

## 依賴邊界（單向 DAG）

- 僅依賴 `our-spatial`（`M1`）、`our-schema`（`M2`）與 `our-sim-kernel`（`M3`），不含任何阻塞 I/O 或全局可變靜態狀態，可直接嵌入 `our-session-net`（`1.4a.2` 在線多席位獨立 `ReplayTime` 與隔離 `Fork` 房間）及離線 AAR 工具。

---

## 驗證測試基準

- [tests/rolling_replay_and_fork_1_4a1.rs](tests/rolling_replay_and_fork_1_4a1.rs)：
  - **萬步滾動淘汰與跨在途包精確重建**：`10,500 ticks` 連續混合戰術指令、GEO 衛通 `3-tick` 在途下行/上行封包與導演干預推演，驗證滑動淘汰後窗口內任意時刻 `state_hash` 100% 逐位恆等；
  - **`ReplayCursor` 雙向拖動、`16x` 倍速播放與 `Fork` 零污染驗證**；
  - **嚴格 `16 KiB` 記憶體配額淘汰與 Fail-Fast 錯誤邊界校驗**；
  - **`proptest` 隨機指令排程、任意檢查點週期與隨機 `Seek / Fork` 恆等性驗證**。

```bash
cargo test -p our-replay-sdk
```
