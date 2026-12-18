//! Compiles the Slint UI. Images are embedded as files (PNG stays
//! compressed), so the binary needs no asset directory at run time.
//!
//! Debug info (element ids for the accessibility/testing API) is always
//! emitted: the headless window test (`tests/headless.rs`) finds buttons
//! through `ElementHandle`, which requires it. The cost is a few kilobytes
//! of strings in the binary.

fn main() {
    let config = slint_build::CompilerConfiguration::new()
        .embed_resources(slint_build::EmbedResourcesKind::EmbedFiles)
        .with_debug_info(true);
    if let Err(e) = slint_build::compile_with_config("ui/app.slint", config) {
        eprintln!("Slint-Übersetzung fehlgeschlagen: {e}");
        std::process::exit(1);
    }
}
