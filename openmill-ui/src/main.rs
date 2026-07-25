mod app;
mod autosave;
mod bundle;
mod errors;
mod generate;
mod history;
mod marching_cubes;
mod setup_sheet;
mod stl_export;
mod viewport;
mod voxel;

use app::OpenMillApp;

fn main() -> eframe::Result<()> {
    // Default `RUST_LOG` so wgpu / naga errors hit the console window
    // launch.bat opens — without this, a pipeline compile or
    // bind-group validation error surfaces as a silent panic. The
    // user can still override with the environment variable.
    if std::env::var_os("RUST_LOG").is_none() {
        std::env::set_var("RUST_LOG", "info,wgpu_core=warn,wgpu_hal=warn,naga=warn");
    }
    env_logger::init();

    // Initialise the global error collector — first access installs
    // the panic hook. Anything caught between here and exit gets
    // shown in a popup so the user has something concrete to share
    // when reporting a bug.
    let _ = errors::global();

    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("OpenMill — 5-Axis CAM")
            .with_inner_size([1400.0, 900.0]),
        ..Default::default()
    };

    let result = eframe::run_native(
        "OpenMill",
        options,
        Box::new(|cc| Ok(Box::new(OpenMillApp::new(cc)))),
    );

    show_captured_errors_dialog();
    result
}

/// If any wgpu / panic errors were captured during the run, write
/// them to `openmill_errors.txt` next to the executable and pop a
/// native dialog so the user can copy the text. The same content was
/// already streamed to `openmill.log` by `env_logger`.
fn show_captured_errors_dialog() {
    let errs = errors::global().snapshot();
    if errs.is_empty() {
        return;
    }
    let body = errs.join("\n\n");
    let path = std::env::current_dir()
        .unwrap_or_default()
        .join("openmill_errors.txt");
    let wrote = std::fs::write(&path, &body).is_ok();
    let preview: String = body.chars().take(1500).collect();
    let suffix = if body.len() > 1500 {
        "\n\n(…truncated — full text is in the file above…)"
    } else {
        ""
    };
    let summary = if wrote {
        format!(
            "OpenMill captured {} error(s) during this run.\n\n\
             Full text written to:\n  {}\n\n\
             Please share that file when reporting the issue.\n\n\
             ── First {} char preview ──\n{}{}",
            errs.len(),
            path.display(),
            preview.len(),
            preview,
            suffix,
        )
    } else {
        format!(
            "OpenMill captured {} error(s) during this run.\n\n\
             (Could not write {} — copy the text below for a bug report.)\n\n\
             {}{}",
            errs.len(),
            path.display(),
            preview,
            suffix,
        )
    };
    rfd::MessageDialog::new()
        .set_title("OpenMill — errors captured")
        .set_level(rfd::MessageLevel::Error)
        .set_description(summary)
        .set_buttons(rfd::MessageButtons::Ok)
        .show();
}
