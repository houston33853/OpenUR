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

### 1.2 外部想定與遙測生態潔淨室互通規範（Clean-Room Interoperability）
1. **知識產權物理紅線**：
   - 嚴禁在倉庫、測試集或任何工具中捆綁、抓取、逆向或引用第三方商業兵棋的官方專有裝備數據庫（如 CMO `DB3000` / `CWDB` `.db3` 庫）及受版權保護的商業/付費想定包；
   - 本地互通 CLI 工具鏈（`our-scenario-import` 與 `our-acmi`，規劃於第三期 `3.3` 生態工具鏈）僅在用戶本機處理**用戶自有版權的開放結構描述文件（JSON / XML / YAML 自創想定）**與**公開遙測規範（Tacview `.acmi` 文本軌跡導入/導出）**；若偵測到引用外部閉源數據庫 ID 且用戶未提供本地開放模板映射表，立即 Fail-Fast 拒絕轉換並列出缺失映射清單；轉換產物強制寫入 `ProvenanceKind`（`ModelPredicted` / `FictionalParam`）與 SHA-256 `ContentHash`。
2. **潔淨室轉換管線與語義映射矩陣（拒絕黑盒 Lua 直跑與靜默丟失）**：

```mermaid
flowchart LR
    SRC["用戶自有開放格式想定<br>+ 本地開放裝備映射表"] --> IMP["our-scenario-import<br>(潔淨室單向語義編譯器)"]
    IMP -->|"通過"| TOML["OUR 標準 .toml 想定<br>(Catalog + InitialEntities + ScenarioTriggers)"]
    IMP -->|"逐項對照"| RPT["ConversionAuditReport.json<br>(精確記錄已映射項 / 近似降維項 / 未支持告警)"]
    TOML -->|"100% 必過"| CHK["our-schema-check 靜態校驗"]
```

   | 外部開放想定語義要素 | OUR 原生確定性目標結構 | 無法一對一映射時的 Fail-Fast / 審計策略 |
   |---|---|---|
   | **參戰陣營、編制樹與開局兵力座標** | `[[org_nodes]]` + `[[initial_entities]]`（WGS84 `LLA -> ECEF`） | 引用未知裝備 ID 且無本地開放模板映射時直接報錯終止（零靜默猜測）。 |
   | **巡邏區、打擊航線、護航/中繼任務與 ROE** | `TaskVerb`（`PatrolCap / ReconZone / RelayOrbit / EngageStrike / Escort`）+ `RoEPolicy` | 不支援的專有微操參數寫入 `ConversionAuditReport` 顯式告警列表。 |
   | **條件事件觸發器（時間/進區/戰損/失聯 -> 動作）** | 想定級 `[[scenario_triggers]]`（`ScenarioTriggerSpec`）與單體級 `Layer 1a` `BehaviorSpec` | 拒絕在主循環內嵌非確定性同步 Lua VM；複雜自定義腳本一律提示遷移至 `Layer 1b` Fuel 受限確定性 `.wasm` 模組。 |
   | **戰後三維軌跡與事件遙測交換** | `our-acmi` 雙向轉換 Tacview `acmi v2.2` 純文本時間軸與 `RollingReplayBuffer` 錄像 | 導出時嚴格按授權席位視角或戰後解密白方視角標註 `ProvenanceKind`。 |

### 1.3 想定級確定性劇本事件觸發器（`ScenarioTriggerSpec`，規劃於 `2.4` 與規則沙箱同階段落地）
為統一支撐演練自動導調劇本（如「開戰 15 分鐘開啟海峽 GNSS 拒止」、「紅方偵察機進入防空識別區即解鎖攔截編隊任務」）與外部開放想定事件遷移，想定文件擴展聲明式 `[[scenario_triggers]]`：
- **確定性觸發條件（`ScenarioCondition`）**：`AtTick(u64)`、`EntityEnteredSphere { faction_id, logical_id_filter, sphere_ecef }`、`FactionAttritionAbove { faction_id, ratio }`、`EntityCommsLostForTicks { entity_id, ticks }` 及布爾組合（`All / Any`）；
- **確定性執行動作（`ScenarioAction`）**：直接複用內核 `Stage 1` 唯一 Canonical 原語（動態投入增援實體、開啟/關閉 GNSS 拒止區、注入分系統故障/干擾、下發新 `MissionTask` 或記錄階段評估里程碑 `FactEvent`），統一以 `EventSourceKind::Rule` 留痕並完整納入 `WorldSnapshot`（`fired_scenario_triggers` 集合）與 `state_hash`，保障 `1x/60x` 快進、回看與 `Fork` 100% 逐位重現。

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

1. **業務定位**：白方導調員在演練過程中用於檢驗指揮員與自主 AI 韌性的受控外部擾動（如突然切斷某中繼鏈路、注入分系統故障、刷出突發搜救或威脅目標、開啟區域衛星導航拒止）。
2. **確定性與可重放鐵律（`Stage 1` 唯一 Canonical 入口）**：
   - **運行期（`tick >= 1` 或已推進會話）**：所有 `DirectorInterventionCmd` 經服務端 `PermissionMask::DIRECTING` 鑑權與強類型參數校驗（`deny_unknown_fields`，拒絕靜默忽略拼寫錯誤）後，統一轉換為 `KernelCommand` 壓入 `SimWorld::submit_input` 隊列，在目標 `tick` 的 **`Stage 0 -> Stage 1`** 按 `(tick, client_seq, source_entity_id)` 全序裁決，並寫入 `TickReport.committed_inputs`；
   - **開局預部署期（`tick == 0` 且處於開房暫停態、`target_tick == 0`）**：允許透過同一套 Canonical 導演執行函數即時完成開局兵力/環境佈置並寫入 `tick = 0` 基準快照，確保開局解凍（Unpause）後從 `WorldSnapshot(0) + committed_inputs(1..=N)` 重演 100% 逐位一致；
   - **嚴禁場外改寫**：禁止在網路收包執行緒或 `Stage 1` 之外直接修改 `hecs::World` 組件，防止破壞已完成 `tick` 的 `state_hash` 與 `WorldSnapshot` 一致性。
3. **標準導演干預原語集合**：
   - `spawn_entity`：按 `logical_id`（及可選釘死 `version`）、`faction_id`、經緯高/ECEF 與 `is_c2_anchor` 動態投入實體（`Stage 1` 結束前自動同步刷新 3D 空間索引，確保當步 `Stage 2` 通信中繼立即可見）；
   - `despawn_entity`：安全移除指定 `target_entity_id`（同步清理空間索引、母艦 `CarrierBay` 掛載引用與規則觸發記錄）；
   - `set_entity_jamming`：對指定實體注入持續外部電磁干擾比 `jamming_ratio`（`[0.0, 1.0]`），在 `Stage 2` 實時觸發帶寬壓縮或斷鏈降級；
   - `set_subsystem_damage`：對指定實體覆寫或注入正交分系統損毀掩碼 `SubsystemMask`（`MOBILITY / SENSOR / COMMS / EFFECTOR / POWER`）；
   - `set_gnss_denial_zone` / `clear_gnss_denial_zone`：動態設置或撤銷三維球域 GNSS 衛星導航拒止區（`zone_id`, `center_ecef` / 經緯高, `radius_m`；區內無地形匹配載具按本機 `CommsSpec.gnss_drift_rate_mps` 累積慣導漂移）。
4. **審計留痕與防洩漏投影邊界**：
   - 每一次導演干預除觸發業務狀態變更事件外，強制額外產出 `FactPayload::DirectorAudit`（`event_type = "director_audit"`, `source_kind = EventSourceKind::Director`），完整記錄 `intervention_kind`、目標實體/區域標識與白方導調理由 `reason`；
   - **防情報洩漏過濾（`AC-027`）**：由於導演審計事件可能引用敵方真實 `EntityId` 或白方內部導調意圖，`projection.rs` 僅向具備 `PermissionMask::DIRECTING` 的白方/復盤歸檔流分發 `director_audit`，嚴禁向紅藍參演席位洩漏跨陣營真實 `EntityId`。

---

## 四、無頭批量評測與多維評估卡（`BatchEvalRunner` 規劃基準）

面向 AI 策略對抗驗證與回歸測試，勝負與效能評估不搞單一擊殺數排名，按五維指標確定性結算：
1. **任務達成率**：偵察覆蓋率、關鍵要地守備/通聯維持時長；
2. **交換效費比**：消耗資源池/載具成本與達成戰術壓制效果之比（檢驗 WRA 條令合理性）；
3. **指管與斷鏈韌性**：強電磁干擾與中繼受損期間，機群自主維持任務與恢復組網耗時；
4. **分系統與保障留存率**：返航存活率與剩餘能源/彈藥儲備；
5. **國際人道法（IHL）合規一票否決/重扣分**：任何觸發 `ihl_audit_alert`（波及 `MedicalUnit` 等受保護對象）的行動均獨立高亮記錄並嚴格扣減合規評分。
