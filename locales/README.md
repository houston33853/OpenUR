# OpenUR 跨語言共享本地化語言包（`locales/`）

本目錄存放供第一期 Rust 客戶端（`our-debug-2d`）與第二期 C++20 3D 視口（`our-viewport`）共讀的標準 `.toml` 介面語言包：
- [zh-TW.toml](zh-TW.toml) — 繁體中文（默認啟動語言，術語嚴格對齊 [TERMINOLOGY_ZH_TW.md](../docs/design/TERMINOLOGY_ZH_TW.md)）
- [en-US.toml](en-US.toml) — 英文基準語言包

## 編寫與對等校驗規範（Fail-Fast Parity）

1. **嚴格禁止未知欄位**：頂層僅允許 `locale_id`、`display_name` 與 `[strings]` 鍵值表。
2. **100% 鍵集合對等**：`en-US.toml` 與 `zh-TW.toml` 的 `[strings]` 鍵集合必須完全一致，嚴禁利用靜默回退掩蓋漏譯或孤兒廢棄鍵。
3. **100% `{placeholder}` 變數對等**：同一鍵在所有語言包中引用的 `{變數名}` 集合必須完全相同（語序可隨自然語言調整），且花括號必須成對閉合。
4. **自動化校驗命令**：
   ```bash
   cargo test -p our-debug-2d --test i18n_and_scenario_product_check
   ```
