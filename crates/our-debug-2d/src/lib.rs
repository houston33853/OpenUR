//! Pure-Rust 2D debugging client (`ROADMAP.md §1.3c`):
//! - `state`: GUI-independent `SandboxViewState` (`PresentationTime` freeze, bookmarks, Track/Truth isolation);
//! - `session`: async QUIC dual-channel `DebugSessionBridge` over `OurClient`;
//! - `i18n`: cross-language TOML localization packs (`zh-TW` / `en-US`) and OS CJK font loader;
//! - `symbology` & `canvas`: composite APP-6 symbology and Floating Origin ENU map canvas;
//! - `app`: four-panel localized `egui` sandbox UI.

#![forbid(unsafe_code)]

pub mod app;
pub mod canvas;
pub mod i18n;
pub mod session;
pub mod state;
pub mod symbology;

pub use app::{CatalogTemplateEntry, SandboxDebugApp};
pub use canvas::CanvasProjection;
pub use i18n::{install_cjk_fonts, I18nCatalog, Lang, LocalePack};
pub use session::{resolve_sibling_server_bin, ConnectMode, DebugError, DebugSessionBridge, SessionMeta};
pub use state::{
    AlertEventEntry, ChapterMilestone, ClusterViewEntry, EntityKey, EntityViewEntry,
    ForkRoomNotice, LeaseStatusNotice, ReplayViewStatus, SandboxSnapshot, SandboxViewState,
    TacticalGraphicView, ViewBookmark,
};
