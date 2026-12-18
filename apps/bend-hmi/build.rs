//! Compiles the Slint UI. Images are embedded as files (PNG stays
//! compressed), so the binary needs no asset directory at run time.

fn main() {
    let config = slint_build::CompilerConfiguration::new()
        .embed_resources(slint_build::EmbedResourcesKind::EmbedFiles);
    if let Err(e) = slint_build::compile_with_config("ui/app.slint", config) {
        eprintln!("Slint-Übersetzung fehlgeschlagen: {e}");
        std::process::exit(1);
    }
}
