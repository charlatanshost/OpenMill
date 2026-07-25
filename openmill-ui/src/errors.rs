//! Process-wide error collector.
//!
//! Anything that wants to surface a fatal-ish event during the app's
//! lifetime pushes a short string here. We hook:
//!
//! - The Rust panic hook (so a thread panic gets captured before the
//!   process unwinds).
//! - The wgpu `on_uncaptured_error` callback on the GPU device (so
//!   shader-compile / validation errors get captured even though
//!   they're delivered through the async error callback).
//!
//! On exit, [`crate::main`] reads the collector and pops a native
//! message dialog if anything is in it, so users can copy the error
//! text and share it when reporting a bug. The same text is also
//! written next to the executable as `openmill_errors.txt`.
//!
//! All access goes through a process-global `OnceLock`; the collector
//! itself is `Arc<Mutex<Vec<String>>>` so cloning it for the wgpu
//! callback is cheap.
use std::sync::{Arc, Mutex, OnceLock};

#[derive(Clone, Default)]
pub struct ErrorCollector {
    inner: Arc<Mutex<Vec<String>>>,
}

impl ErrorCollector {
    /// Append a record. Also writes to `log::error!` so the line
    /// shows up in `openmill.log` and the console.
    pub fn push(&self, msg: impl Into<String>) {
        let msg = msg.into();
        log::error!("{msg}");
        if let Ok(mut g) = self.inner.lock() {
            g.push(msg);
        }
    }

    /// Read a copy of every captured record. Cheap — used at exit and
    /// when the user opens the in-app errors panel.
    pub fn snapshot(&self) -> Vec<String> {
        self.inner
            .lock()
            .map(|g| g.clone())
            .unwrap_or_default()
    }

    pub fn is_empty(&self) -> bool {
        self.inner.lock().map(|g| g.is_empty()).unwrap_or(true)
    }

    pub fn len(&self) -> usize {
        self.inner.lock().map(|g| g.len()).unwrap_or(0)
    }
}

/// Process-global collector. First access installs the panic hook.
pub fn global() -> ErrorCollector {
    static C: OnceLock<ErrorCollector> = OnceLock::new();
    C.get_or_init(|| {
        let c = ErrorCollector::default();
        install_panic_hook(c.clone());
        c
    })
    .clone()
}

fn install_panic_hook(collector: ErrorCollector) {
    let original = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        // Capture before delegating so we still print a panic
        // backtrace (default hook) and the process exit dialog can
        // include the message.
        let location = info
            .location()
            .map(|l| format!("{}:{}", l.file(), l.line()))
            .unwrap_or_else(|| "<unknown>".into());
        let payload = info
            .payload()
            .downcast_ref::<&str>()
            .copied()
            .or_else(|| info.payload().downcast_ref::<String>().map(String::as_str))
            .unwrap_or("<no payload>");
        collector.push(format!("PANIC at {location}: {payload}"));
        original(info);
    }));
}
