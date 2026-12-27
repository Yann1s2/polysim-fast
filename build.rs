//! Compile the supplied, version-pinned physics to Rust, entirely offline.
#[cfg(feature = "native")]
#[path = "codegen/mod.rs"]
mod codegen;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=codegen");
    #[cfg(feature = "native")]
    build_native();
}

#[cfg(feature = "native")]
fn build_native() {
    use sha2::{Digest, Sha256};
    use std::{env, fs, path::PathBuf};

    // A local, generated Rust file can also be used for an offline rebuild.
    // Only accept the exact output of this revision of the translator.
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("physics.rs");
    println!("cargo:rerun-if-env-changed=POLYSIM_WASM");
    println!("cargo:rerun-if-env-changed=POLYSIM_NATIVE_RS");
    let wasm = env::var_os("POLYSIM_WASM");
    let saved = PathBuf::from("native/physics.rs");
    let source = env::var_os("POLYSIM_NATIVE_RS")
        .map(PathBuf::from)
        .or_else(|| {
            (wasm.is_none() && !std::path::Path::new("physics.wasm").exists() && saved.exists())
                .then_some(saved)
        });
    if let Some(path) = source {
        println!("cargo:rerun-if-changed={}", path.display());
        let bytes = fs::read(&path).expect("cannot read pretranslated Rust source");
        assert_eq!(
            format!("{:x}", Sha256::digest(&bytes)),
            "30d537ed399edb30ba83ee43bc37b4d33b100b895c67fa0784da717deba78787",
            "Rust physics source has changed, regenerate from the verified 0.6.3 module"
        );
        fs::write(out, bytes).unwrap();
        return;
    }
    let input = PathBuf::from(wasm.unwrap_or_else(|| "physics.wasm".into()));
    println!("cargo:rerun-if-changed={}", input.display());
    let bytes = fs::read(&input).unwrap_or_else(|e| {
        panic!(
            "Native build needs the 0.6.3 physics file at {} or POLYSIM_WASM: {e}",
            input.display()
        )
    });
    // Only translate the reviewed ABI, instruction set and memory layout.
    assert_eq!(
        format!("{:x}", Sha256::digest(&bytes)),
        "d4ef02676973d41afc34b23b5248f6950b35dc4cc7e3047e3a9c6bd88e4c180e",
        "unsupported PolyTrack physics build"
    );
    fs::write(out, codegen::translate(&bytes)).unwrap();
}
