# OUR 作戰想定編排、演練導調（SimOps）與無頭評測規範

> **術語糾偏說明**：本專案為嚴謹的開源無人協同與多層級指揮推演基礎設施，其房間組織、想定部署、導演故障注入與戰役評估屬於**演練導調與想定運作（Simulation & Exercise Operations, `SimOps` / `EXCON`）**，嚴禁混用商業網遊的「遊戲運營（`GameOps`）」概念，以免引入留存變現或數值魔改等概念污染。

---

## 一、零硬編碼鐵律：`Catalog` 與 `Scenario` 的正交分離

系統嚴禁在任何 Rust / C++20 產品功能源碼（`src/`）中硬編碼測試地理座標、特定裝備 `logical_id` 或武器槽位名稱。一切推演與自動化驗收測試統一透過聲明式 `.toml` 文件驅動：

```mermaid
flowchart LR
    CAT["開放目錄 (Catalog)<br>templates + org_nodes<br>(SHA-256 內容尋址不可變)"] --> SCEN["作戰想定 (CompiledScenario)<br>+ [initial_camera]<br>+ [[initial_entities]]"]
    SCEN -->|our-schema-check 靜態校驗| BIN["our-server --scenario"]
    SCEN -->|動態提取模板選單與初始視口| UI["our-debug-2d / our-viewport"]
```

### 1.1 想定文件結構規範（參考 [scenarios/joint_sandbox_demo.toml](../scenarios/joint_sandbox_demo.toml)）
1. **`schema_version = 1`**：頂層格式版本號（啟用 `deny_unknown_fields`，任何拼寫錯誤當場報錯）。
2. **`[initial_camera]`（可選）**：定義客戶端載入該想定時的初始觀察錨點（`lat_deg`, `lon_deg`, `alt_m`, `half_extent_m` 範圍 `[500.0, 6_000_000.0]`）。未指定時客戶端默認以 `(0°, 0°)` 全球戰略視角啟動。
3. **`[[templates]]` 與 `[[org_nodes]]`**：定義本場參演裝備模板（強制標註 `provenance`）與無環編制樹（三色 DFS 攔截環路與跨陣營越界）。
4. **`[[initial_entities]]`（開局 `tick = 0` 兵力部署）**：
   - 顯式指定 `logical_id`、建議釘死 `version`（避免同邏輯名下存在輕量測試版 `v2` 時隱式漂移）、`faction_id`、`lat_deg`、`lon_deg`、`alt_m` 與 `is_c2_anchor`；
   - `our-schema-check` 會在離線階段強制驗證：引用的模板必須存在、必須具備 `TransformSpec`、且僅當模板具備 `CommsSpec` 時才允許設 `is_c2_anchor = true`。

---

## 二、八維正交權限與演練席位分工矩陣

服務端 [auth.rs](../crates/our-session-net/src/auth.rs) 絕不信任客戶端自稱身份，僅根據 `server.toml` 中預配置的令牌映射 `(FactionId, PermissionMask)`：

| 典型演練席位 | 綁定陣營 | 授予的正交權限集合 (`PermissionKind`) | 允許執行的操作邊界 |
|---|---|---|---|
| **公開觀摩 / 大屏席** | 中立或指定陣營 | `observation` | 只讀訂閱授權視角態勢與本地凍結，禁止下達任何指令或接管。 |
| **前線分隊操作員** | 紅方或藍方 | `observation`, `interaction`, `control` | 申請本陣營單位 `ControlSlot` 租約遙控、調整單體姿態與 EMCON。 |
| **戰役指揮與復盤分析席** | 紅方或藍方 | `observation`, `interaction`, `control`, `analysis` | 下達編隊 `MissionTask`、調閱 `RollingReplayBuffer` 滾動回看與發起平行 `Fork`。 |
| **白方演練導調席（EXCON / Director）** | 全局跨陣營視角 | 全權限（含 `directing`, `administration`） | 控制全局暫停/倍速、跨陣營全透明觀察、動態注入電磁壓制/GNSS 拒止/故障與增援兵力。 |

---

## 三、演練導演干預（`DirectorIntervention`）設計與審計規範

1. **業務定位**：白方導調員在演練過程中用於檢驗指揮員與自主 AI 韌性的受控外部擾動（如突然切斷某中繼鏈路、刷出突發搜救或威脅目標、開啟區域衛星導航拒止）。
2. **確定性與可重放鐵律**：
   - 所有運行期導演干預必須收斂為內核 `Stage 1` 確定性指令（按 `(tick, client_seq)` 全序裁決），禁止場外直接改寫 ECS 組件；
   - 每一次干預必須強制發出 `source_kind = EventSourceKind::Director` 且攜帶導調理由（`reason`）的 `FactEvent`，在賽後復盤（AAR）與審計日誌中與自然交戰事件（`Rule` / `Player`）清晰區分。

---

## 四、無頭批量評測與多維評估卡（`BatchEvalRunner` 規劃基準）

面向 AI 策略對抗驗證與回歸測試，勝負與效能評估不搞單一擊殺數排名，按五維指標確定性結算：
1. **任務達成率**：偵察覆蓋率、關鍵要地守備/通聯維持時長；
2. **交換效費比**：消耗資源池/載具成本與達成戰術壓制效果之比（檢驗 WRA 條令合理性）；
3. **指管與斷鏈韌性**：強電磁干擾與中繼受損期間，機群自主維持任務與恢復組網耗時；
4. **分系統與保障留存率**：返航存活率與剩餘能源/彈藥儲備；
5. **國際人道法（IHL）合規一票否決/重扣分**：任何觸發 `ihl_audit_alert`（波及 `MedicalUnit` 等受保護對象）的行動均獨立高亮記錄並嚴格扣減合規評分。
