//! Cross-language TOML localization packs (`locales/zh-TW.toml`, `locales/en-US.toml`) and OS CJK
//! font configuration for `egui` (`TERMINOLOGY_ZH_TW.md`).
//!
//! Uses standard `.toml` packs shared across Phase 1 Rust (`our-debug-2d`) and Phase 2 C++20
//! (`our-viewport`), enforcing Fail-Fast key-set and `{placeholder}` parity between locales.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use eframe::egui::{self, FontData, FontDefinitions, FontFamily};
use serde::Deserialize;

use crate::session::DebugError;

const BUILTIN_ZH_TW_TOML: &str = include_str!("../../../locales/zh-TW.toml");
const BUILTIN_EN_US_TOML: &str = include_str!("../../../locales/en-US.toml");

/// Supported built-in UI languages (switchable at runtime with zero restart).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Lang {
    #[default]
    ZhTw,
    EnUs,
}

impl Lang {
    pub fn from_tag(tag: &str) -> Result<Self, DebugError> {
        match tag.trim() {
            "zh-TW" | "zh_TW" | "zh-Hant" | "zh" => Ok(Self::ZhTw),
            "en-US" | "en_US" | "en" => Ok(Self::EnUs),
            other => Err(DebugError::InvalidArg {
                reason: format!("unsupported --lang '{other}' (expected 'zh-TW' or 'en-US')"),
            }),
        }
    }

    #[inline]
    pub const fn code(self) -> &'static str {
        match self {
            Self::ZhTw => "zh-TW",
            Self::EnUs => "en-US",
        }
    }
}

/// Validated single-locale string table loaded from a `.toml` language pack.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LocalePack {
    pub locale_id: String,
    pub display_name: String,
    pub strings: BTreeMap<String, String>,
}

impl LocalePack {
    pub fn from_toml_str(src: &str) -> Result<Self, DebugError> {
        let pack: Self = toml::from_str(src).map_err(|err| DebugError::InvalidArg {
            reason: format!("invalid locale TOML: {err}"),
        })?;
        if pack.locale_id.trim().is_empty() || pack.display_name.trim().is_empty() {
            return Err(DebugError::InvalidArg {
                reason: "locale_id and display_name must be non-empty".to_owned(),
            });
        }
        if pack.strings.is_empty() {
            return Err(DebugError::InvalidArg {
                reason: format!("locale '{}' contains zero string entries", pack.locale_id),
            });
        }
        for (k, v) in &pack.strings {
            let _ = extract_placeholders(v).map_err(|reason| DebugError::InvalidArg {
                reason: format!("locale '{}' key '{k}': {reason}", pack.locale_id),
            })?;
        }
        Ok(pack)
    }

    pub fn from_toml_file(path: &Path) -> Result<Self, DebugError> {
        let raw = fs::read_to_string(path).map_err(|source| DebugError::Io {
            context: "read locale TOML file",
            source,
        })?;
        Self::from_toml_str(&raw)
    }

    /// Enforce 100% key parity and `{placeholder}` parity against a reference pack Fail-Fast.
    pub fn verify_parity_with(&self, other: &Self) -> Result<(), DebugError> {
        let self_keys: BTreeSet<&String> = self.strings.keys().collect();
        let other_keys: BTreeSet<&String> = other.strings.keys().collect();

        let missing_in_other: Vec<&str> = self_keys
            .difference(&other_keys)
            .map(|s| s.as_str())
            .collect();
        if !missing_in_other.is_empty() {
            return Err(DebugError::InvalidArg {
                reason: format!(
                    "locale '{}' missing keys present in '{}': {:?}",
                    other.locale_id, self.locale_id, missing_in_other
                ),
            });
        }

        let extra_in_other: Vec<&str> = other_keys
            .difference(&self_keys)
            .map(|s| s.as_str())
            .collect();
        if !extra_in_other.is_empty() {
            return Err(DebugError::InvalidArg {
                reason: format!(
                    "locale '{}' has orphan keys absent from '{}': {:?}",
                    other.locale_id, self.locale_id, extra_in_other
                ),
            });
        }

        for (key, self_val) in &self.strings {
            let other_val = &other.strings[key];
            let p_a = extract_placeholders(self_val).map_err(|r| DebugError::InvalidArg {
                reason: format!("locale '{}' key '{key}': {r}", self.locale_id),
            })?;
            let p_b = extract_placeholders(other_val).map_err(|r| DebugError::InvalidArg {
                reason: format!("locale '{}' key '{key}': {r}", other.locale_id),
            })?;
            if p_a != p_b {
                return Err(DebugError::InvalidArg {
                    reason: format!(
                        "placeholder mismatch for key '{key}': '{}' has {:?} vs '{}' has {:?}",
                        self.locale_id, p_a, other.locale_id, p_b
                    ),
                });
            }
        }
        Ok(())
    }
}

/// Verified dual-locale registry providing O(log N) lookup and `{param}` formatting.
#[derive(Debug, Clone)]
pub struct I18nCatalog {
    zh_tw: LocalePack,
    en_us: LocalePack,
}

impl I18nCatalog {
    /// Load and cross-verify the built-in `zh-TW` and `en-US` packs Fail-Fast.
    pub fn builtin() -> Result<Self, DebugError> {
        let zh_tw = LocalePack::from_toml_str(BUILTIN_ZH_TW_TOML)?;
        let en_us = LocalePack::from_toml_str(BUILTIN_EN_US_TOML)?;
        en_us.verify_parity_with(&zh_tw)?;
        Ok(Self { zh_tw, en_us })
    }

    #[inline]
    pub fn pack(&self, lang: Lang) -> &LocalePack {
        match lang {
            Lang::ZhTw => &self.zh_tw,
            Lang::EnUs => &self.en_us,
        }
    }

    /// Look up a static message key in `lang` (panics in debug/test builds if key is unregistered).
    #[inline]
    pub fn t<'a>(&'a self, lang: Lang, key: &'a str) -> &'a str {
        match self.pack(lang).strings.get(key) {
            Some(val) => val.as_str(),
            None => {
                debug_assert!(false, "unregistered i18n key '{key}'");
                key
            }
        }
    }

    /// Format a parameterized message template (`{name}` placeholders) in `lang`.
    pub fn tf(&self, lang: Lang, key: &str, args: &[(&str, &str)]) -> String {
        let tpl = self.t(lang, key);
        interpolate_template(tpl, args)
    }

    /// Resolve a `FactEvent::event_type` identifier into its localized human-readable label,
    /// preserving custom/modded event type identifiers verbatim when not in core dictionary.
    pub fn event_label<'a>(&'a self, lang: Lang, event_type: &'a str) -> &'a str {
        let lookup_key = format!("ev_{event_type}");
        self.pack(lang)
            .strings
            .get(&lookup_key)
            .map(String::as_str)
            .unwrap_or(event_type)
    }
}

fn extract_placeholders(template: &str) -> Result<BTreeSet<String>, &'static str> {
    let mut set = BTreeSet::new();
    let mut chars = template.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '{' {
            let mut name = String::new();
            let mut closed = false;
            for next in chars.by_ref() {
                if next == '}' {
                    closed = true;
                    break;
                }
                if next == '{' {
                    return Err("nested '{' in placeholder");
                }
                name.push(next);
            }
            if !closed {
                return Err("unclosed '{' in template");
            }
            if name.trim().is_empty() {
                return Err("empty '{}' placeholder name");
            }
            set.insert(name);
        } else if ch == '}' {
            return Err("unmatched '}' in template");
        }
    }
    Ok(set)
}

fn interpolate_template(template: &str, args: &[(&str, &str)]) -> String {
    let mut out = String::with_capacity(template.len() + 16);
    let mut chars = template.chars();
    while let Some(ch) = chars.next() {
        if ch == '{' {
            let mut name = String::new();
            for next in chars.by_ref() {
                if next == '}' {
                    break;
                }
                name.push(next);
            }
            if let Some((_, val)) = args.iter().find(|(k, _)| *k == name) {
                out.push_str(val);
            } else {
                debug_assert!(false, "missing i18n template argument '{name}'");
                out.push('{');
                out.push_str(&name);
                out.push('}');
            }
        } else {
            out.push(ch);
        }
    }
    out
}

/// System CJK font search order across macOS, Linux, and Windows (avoiding bundling 20MB+ fonts in Git).
const SYSTEM_CJK_FONT_CANDIDATES: &[&str] = &[
    "/System/Library/Fonts/STHeiti Medium.ttc",
    "/System/Library/Fonts/Hiragino Sans GB.ttc",
    "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJKtc-Regular.otf",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    r"C:\Windows\Fonts\msjh.ttc",
    r"C:\Windows\Fonts\msyh.ttc",
];

/// Install an explicit `--font` or auto-detected OS CJK fallback font into `egui::Context` so
/// Traditional Chinese glyphs render cleanly without tofu boxes.
pub fn install_cjk_fonts(
    ctx: &egui::Context,
    explicit_font_path: Option<&Path>,
) -> Result<Option<PathBuf>, DebugError> {
    let chosen_path = if let Some(explicit) = explicit_font_path {
        if !explicit.is_file() {
            return Err(DebugError::InvalidArg {
                reason: format!("specified --font file does not exist: {}", explicit.display()),
            });
        }
        Some(explicit.to_path_buf())
    } else {
        SYSTEM_CJK_FONT_CANDIDATES
            .iter()
            .map(PathBuf::from)
            .find(|p| p.is_file())
    };

    let Some(font_path) = chosen_path else {
        return Ok(None);
    };

    let bytes = fs::read(&font_path).map_err(|source| DebugError::Io {
        context: "read CJK font file",
        source,
    })?;

    let mut fonts = FontDefinitions::default();
    fonts
        .font_data
        .insert("cjk_fallback".to_owned(), Arc::new(FontData::from_owned(bytes)));

    if let Some(prop) = fonts.families.get_mut(&FontFamily::Proportional) {
        prop.push("cjk_fallback".to_owned());
    }
    if let Some(mono) = fonts.families.get_mut(&FontFamily::Monospace) {
        mono.push("cjk_fallback".to_owned());
    }

    ctx.set_fonts(fonts);
    Ok(Some(font_path))
}
