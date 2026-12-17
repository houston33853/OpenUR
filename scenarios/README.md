# OpenUR 產品化作戰想定庫（`scenarios/`）

本目錄存放完整可開房運行與試玩的聲明式 `.toml` 作戰想定文件（`CompiledScenario`），嚴格實現**測試與演示數據對引擎/UI 產品源碼的零侵入**。

## 現有想定清單

- [joint_sandbox_demo.toml](joint_sandbox_demo.toml) — **海空岸防聯合無人協同演示想定**：包含偵察中繼無人機、多通道察打干擾無人機、岸基防空導彈連（含 `1.5 km..38 km` 環形射界盲區孔洞）、遠程預警雷達、受保護民用醫院、兩級編制樹、`[initial_camera]` 初始鏡頭、5 個模板之內容尋址 `glb_asset_hash`（對應 `our-gen-unit-assets` 離線 PBR `.glb` 參考資產包）以及 7 個 `tick = 0` 開局紅藍部署實體。

## 想定校驗與運行命令

```bash
# 1. 離線 Fail-Fast 結構、引用與 SHA-256 校驗
cargo run -p our-schema --bin our-schema-check -- --print-hashes scenarios/joint_sandbox_demo.toml

# 2. 在 3D 行星級戰術視口中直接載入試玩（自動升級 A1 -> M5 PBR .glb 模型）
cargo build --release -p our-session-net --bin our-server && \
./viewport/build/release/our-viewport --local-mode --scenario scenarios/joint_sandbox_demo.toml

# 3. 在 2D 雙語態勢沙盤中載入試玩
cargo run -p our-debug-2d -- --local-mode --scenario scenarios/joint_sandbox_demo.toml
```

詳細編排與導調規範見 [SCENARIO_AND_DIRECTOR_OPS.md](../docs/SCENARIO_AND_DIRECTOR_OPS.md)。
