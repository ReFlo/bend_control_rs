//! Linker arguments for cortex-m-rt (`memory.x` comes from the
//! `memory-x` feature of embassy-stm32). Passed here and not via
//! `.cargo/config.toml` so that a `RUSTFLAGS` environment variable (as in
//! CI) does not drop them.

fn main() {
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
}
