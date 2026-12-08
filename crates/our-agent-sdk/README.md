# our-agent-sdk (M7b)

OUR 專案的異步外部策略 Agent SDK（Rust 參考實現，對應 [ARCHITECTURE.md](../../docs/architecture/ARCHITECTURE.md) `M7b` 與 [ROADMAP.md](../../docs/architecture/ROADMAP.md) `§1.4b.1`）。單向依賴 `our-spatial`、`our-schema`、`our-sim-kernel` 與 `our-session-net`。

## 職責邊界與核心設計不變量

1. **`OnboardAI` 與 `SimulatedOperatorAI` 同構雙角色接入（[REQUIREMENTS.md](../../docs/design/REQUIREMENTS.md) `§5.1–§5.2`）**：
   - 使用同一套 `AgentSession::run_slot_policy` 與 `ObservationSnapshot` 介面即可無縫切換 `AgentRole::OnboardAi`（前線載具端側）與 `AgentRole::SimulatedOperatorAi`（後方指揮席位）；
   - 當處於 `AgentRole::OnboardAi` 且更高優先級遠程席位（`HumanRemote` / `SimulatedOperatorAI`）持鎖時，`run_slot_policy` 自動退居低頻心跳熱備，並在遠程斷鏈（`CommsLost`）或釋放瞬間以零鏈路延遲接管飛控。
2. **非阻塞 QUIC 雙通道收發 × 真實策略活性看門狗（Policy-Coupled Liveness）**：
   - 後台獨立接收任務持續排空 QUIC `BiStream`（`ObservedSnapshotBatch` / `FactEventBatch` / `ControlLeaseAck`）與 `Datagram`（56B `StateFrame`）並以複合視角隔離合併己方單位與非友方航跡（遵守 `Lesson 15` 與 `Lesson 18`），慢速推理絕不反壓服務端發送佇列；
   - **拒絕「策略死鎖仍由後台定時器偽造心跳」的反模式**：`LeaseHeartbeat` 嚴格綁定於策略迴圈單步推進——一旦外部策略阻塞超過服務端 `lease_timeout_ticks`（預設 `2.0 s`）或進程崩潰，服務端 `Stage 3` 必定準時吊銷令牌並觸發 `OnboardAI / ScriptedBot` 端側兜底，房間時鐘與其他單位零卡頓。
3. **少於 50 行閉環範例與硬體協議物理隔離（[REQUIREMENTS.md](../../docs/design/REQUIREMENTS.md) `§8.2`）**：
   - 完整雙角色攔截/巡邏範例見 [examples/minimal_policy_agent.rs](examples/minimal_policy_agent.rs)（共 45 行，零硬編碼測試座標或伺服器位址）；
   - 嚴格物理隔離：零依賴、零橋接 MAVLink、PX4、ArduPilot 等任何現實無人機飛控硬體協議。

## 驗證方法

```bash
cargo test -p our-agent-sdk
cargo build -p our-agent-sdk --example minimal_policy_agent
cargo clippy --workspace --all-targets -- -D warnings
```
