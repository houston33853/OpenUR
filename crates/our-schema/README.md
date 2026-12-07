# our-schema (M2)

OUR 專案的組件化三層開放領域建模 Schema、字典定義與內容尋址校驗模組（僅單向依賴 `M1: our-spatial`，對內核運行時與網路渲染零感知）。

## 職責邊界（節點 1.2a）

1. **步驟 `1.2a.1`（已落實）：基礎領域字典與確定性屬性包**
   - `ContentHash`（32 字節不可變 SHA-256 指紋與 64 位十六進制 Fail-Fast 解析）；
   - `SubsystemMask`（五維正交分系統受損位掩碼：`MOBILITY / SENSOR / COMMS / EFFECTOR / POWER`，嚴格攔截未知高位）；
   - `EffectChannelId`（內置 8 大正交作用通道常量 + 支持創作者按 `UPPER_SNAKE_CASE` 開放擴展新通道）與 `ChannelContribution / FalloffCurve`；
   - `ProvenanceMeta`（強制標註真實/虛構/模型推測溯源與許可證並自動裁剪空白）、`ProtectedStatus`（IHL 受保護民用/醫療標籤）、`PostureState`、`RoEPolicy`、`EmconLevel`、`SensorDomain`、`CommsBearerKind` 及組合式軍標規格 `SymbolTemplateSpec`；
   - `PropertyBag`（基於有序 `BTreeMap`、`-0.0` 規範化浮點與單一 `postcard` 規範序列化的確定性開放屬性表，杜絕 `HashMap` 亂序導致雜湊漂移）。
2. **步驟 `1.2a.2`（已落實）：`EntityTemplate::ComponentBundle` 組件化模板與多版本並存隔離（`AC-033`）**
   - Layer 0 正交原子組件規格：`IdentitySpec`、`TransformSpec`、`KinematicsSpec`、`IntegritySpec`（`BTreeMap<EffectChannelId, ChannelResistance>` 抗性與分系統映射）、`PostureSpec`、`SignaturesSpec`（含內核 `acoustic_sig` 與 `DecoyEmitterSpec` 電磁誘餌）、`CommsSpec`（物理 `CommsBearerSpec` 與邏輯 `TDL` 網路分離、中繼跳數及視覺地形匹配抗 GNSS 拒止）、`SensorSpec`、`EffectorSpec`（直射 / 4 類非涉密抽象彈道 `TrajectoryProfileKind` / `PersistentVolume` 體積場，嚴格對齊線協議 `32` 槽位掩碼上限）、`ResourcePoolSpec`、`ControlSlotSpec`、`CarrierBaySpec`；
   - Layer 1a/1b `BehaviorSpec`（聲明式門檻觸發規則與可選 `.wasm` 沙箱策略雜湊掛點）及純裝飾性 `PresentationSpec`（`A0/A1` 佔位包圍盒、可選 `.glb` 內容雜湊、FLU 機身外置多視角攝像頭 `CameraMountSpec` 及與內核聲學嚴格分離的 `audio_profile_id`）；
   - 跨組件引用完整性與物理一致性 Fail-Fast 校驗（如無 `TransformSpec` 禁止掛載機動/感測/作用器、遠程接管槽位強制依賴物理通信承載、作用器資源消耗強制校驗資源池存在性與上限）；
   - 基於域分離標籤 + `postcard` 規範二進位序列化的不可變 `template_hash (SHA-256)` 計算與反序列化防篡改校驗，支持同進程同時載入同一邏輯單位 `v1` / `v2` 互不覆蓋（驗證 `AC-033`）。
3. **步驟 `1.2a.3`（已落實）：`OrgNode` 編制樹防環路 DAG 校驗與 `CatalogRegistry`**
   - `FactionId`（對齊線協議 `uint32`）、`OrgId`（強制 `>= 1` 對齊 `uint64`）與空間解耦的 `OrgNode`（強制名稱非空、剔除 `EntityId(0)`、`direct_members` 升序去重）；
   - `OrgHierarchy`（三色 DFS 徹底攔截自環與跨多節點環路、懸空 `parent_org` 及跨陣營上下級越界，並提供確定性子樹成員聚合計數與雜湊）；
   - `CatalogRegistry`（`ContentHash` 主索引 + `(logical_id, version)` 二級索引：支持 `v1`/`v2` 並存與冪等重複註冊，嚴禁篡改已發布同版本號內容，滿足 `AC-033`）。
4. **步驟 `1.2a.4` 與產品化想定擴展（已落實）：`our-schema-check` CLI 與零侵入 `CompiledScenario`**
   - `CatalogManifest`（`deny_unknown_fields` TOML 清單編譯與可選 `expected_template_hash` 校驗）、`ContentHash` 雙模式序列化（二進位 32B / TOML 64 字元十六進制）；
   - **正交想定部署擴展（`CompiledScenario`）**：在保持 `CatalogRegistry::catalog_hash()` 純淨不可變的前提下，支持可選 `[initial_camera]`（初始視口經緯高與半徑校驗）與 `[[initial_entities]]`（`tick = 0` 開局部署：強制校驗模板存在性、`TransformSpec` 與 `is_c2_anchor -> CommsSpec` 合法性），徹底消除產品代碼中的硬編碼測試數據；
   - `our-schema-check` 獨立 CLI 二進位（支援 `--print-hashes` 輸出所有模板內容指紋、組織數目與開局實體數，任何缺欄位 / 非法組件組合 / 組織環路 / 懸空引用 / SHA-256 不符一律非零退出碼攔截）；
   - 範例目錄清單 [starter_catalog.toml](examples/starter_catalog.toml) 與完整聯合演示想定 [joint_sandbox_demo.toml](../../scenarios/joint_sandbox_demo.toml)。

## 驗證方法

```bash
cargo test -p our-schema
cargo run -p our-schema --bin our-schema-check -- --print-hashes \
  crates/our-schema/examples/starter_catalog.toml \
  scenarios/joint_sandbox_demo.toml
cargo clippy --workspace --all-targets -- -D warnings
```
