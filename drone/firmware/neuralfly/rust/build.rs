// The crate is no_std, so a macOS cdylib (used only by the Python parity test) must be
// told to link libSystem itself. Static library builds are unaffected.
fn main() {
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("macos") {
        println!("cargo:rustc-cdylib-link-arg=-lSystem");
    }
    println!("cargo:rerun-if-changed=build.rs");
}
