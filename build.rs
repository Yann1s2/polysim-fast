//! Compile the verified PolyTrack physics to Rust, fetching it only if missing.
use std::{env, path::PathBuf};

#[cfg(feature = "native")]
#[path = "codegen/mod.rs"]
mod codegen;

fn main() {
    println!("cargo:rustc-check-cfg=cfg(polysim_decomp)");
    println!("cargo:rerun-if-env-changed=POLYSIM_DECOMP_LIB");
    if let Some(dir) = std::env::var_os("POLYSIM_DECOMP_LIB") {
        let path = std::path::PathBuf::from(dir);
        assert!(
            path.is_absolute(),
            "use an absolute path to the local adapter libraries"
        );
        assert_eq!(std::env::var("CARGO_CFG_TARGET_ENDIAN").unwrap(), "little");
        println!("cargo:rustc-cfg=polysim_decomp");
        println!("cargo:rustc-link-search=native={}", path.display());
        for lib in [
            "polysim_adapter",
            "polytrack_physics",
            "pt_bullet",
            "pt_detmath",
        ] {
            let file = path.join(format!("lib{lib}.a"));
            assert!(file.is_file(), "missing {}", file.display());
            println!("cargo:rerun-if-changed={}", file.display());
            println!("cargo:rustc-link-lib=static:-bundle={lib}");
        }
        let cpp = match std::env::var("CARGO_CFG_TARGET_OS").unwrap().as_str() {
            "macos" => "c++",
            "linux" => "stdc++",
            _ => panic!("local adapter requires macOS or Linux"),
        };
        println!("cargo:rustc-link-lib={cpp}");
    } else {
        #[cfg(feature = "bundled")]
        link_bundled_runtime();
    }

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=codegen");
    println!("cargo:rerun-if-env-changed=POLYSIM_WASM");
    let wasm = env::var_os("POLYSIM_WASM")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("physics.wasm"));
    #[cfg(feature = "native")]
    let wasm = build_native(wasm);
    // Examples and parity tests can reuse the same file with Wasmtime.
    println!("cargo:rustc-env=POLYSIM_BUILD_WASM={}", wasm.display());
}

// Only select this archive for the Rust target it was built for. A developer
// checkout provided via POLYSIM_DECOMP_LIB above always takes precedence.
#[cfg(feature = "bundled")]
fn link_bundled_runtime() {
    use sha2::{Digest, Sha256};

    if env::var("TARGET").as_deref() != Ok("aarch64-apple-darwin") {
        return;
    }
    let dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("runtime/macos-arm64");
    let archive = dir.join("libpolysim_runtime.a");
    println!("cargo:rerun-if-changed={}", archive.display());
    let bytes = std::fs::read(&archive).expect(
        "missing runtime/macos-arm64/libpolysim_runtime.a, restore it or use --no-default-features --features native",
    );
    assert_eq!(
        format!("{:x}", Sha256::digest(bytes)),
        "cff563f008900d91f3ec0a4b88dcfbd0a55b3c0da3cd29b6f705eb267ad209ad",
        "unexpected PolySim runtime, restore the checked-in library before linking"
    );
    println!("cargo:rustc-cfg=polysim_decomp");
    println!("cargo:rustc-link-search=native={}", dir.display());
    println!("cargo:rustc-link-lib=static=polysim_runtime");
    println!("cargo:rustc-link-lib=c++");
}

#[cfg(feature = "native")]
fn build_native(mut input: PathBuf) -> PathBuf {
    use sha2::{Digest, Sha256};
    use std::fs;

    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("physics.rs");
    println!("cargo:rerun-if-env-changed=POLYSIM_NATIVE_RS");
    let missing = env::var_os("POLYSIM_WASM").is_none() && !input.try_exists().unwrap();
    let saved = PathBuf::from("native/physics.rs");
    let source = env::var_os("POLYSIM_NATIVE_RS")
        .map(PathBuf::from)
        .or_else(|| (missing && saved.exists()).then_some(saved));

    // A local translation also works without the module or a network connection.
    if let Some(path) = source {
        println!("cargo:rerun-if-changed={}", path.display());
        let bytes = fs::read(&path).expect("cannot read pretranslated Rust source");
        assert_eq!(
            format!("{:x}", Sha256::digest(&bytes)),
            "30d537ed399edb30ba83ee43bc37b4d33b100b895c67fa0784da717deba78787",
            "Rust physics source has changed, regenerate from the verified 0.6.3 module"
        );
        fs::write(out, bytes).unwrap();
        return input;
    }
    if missing {
        input = out.with_file_name("polytrack-0.6.3.wasm");
    }
    let cache_miss = missing && !input.try_exists().unwrap();
    let bytes = if cache_miss {
        download()
    } else {
        fs::read(&input)
            .unwrap_or_else(|e| panic!("Cannot read physics module at {}: {e}", input.display()))
    };
    // Only cache and translate the reviewed ABI, instruction set and memory layout.
    assert_eq!(
        format!("{:x}", Sha256::digest(&bytes)),
        "d4ef02676973d41afc34b23b5248f6950b35dc4cc7e3047e3a9c6bd88e4c180e",
        "unsupported PolyTrack physics build"
    );
    if cache_miss {
        let tmp = input.with_extension("partial");
        fs::write(&tmp, &bytes).expect("cannot write physics cache");
        fs::rename(tmp, &input).expect("cannot install physics cache");
    }
    // Cargo timestamps build inputs before running this script. Tracking its own
    // freshly written cache as an input would recompile the crate on the next run.
    if !missing {
        println!("cargo:rerun-if-changed={}", input.display());
    }
    fs::write(out, codegen::translate(&bytes)).unwrap();
    input
}

#[cfg(feature = "native")]
fn download() -> Vec<u8> {
    const URL: &str = "https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm";
    const HELP: &str =
        "Provide physics.wasm in the crate root or set POLYSIM_WASM to its absolute path.";
    if env::var("CARGO_NET_OFFLINE").is_ok_and(|v| v == "true" || v == "1") {
        panic!("Physics module unavailable offline. {HELP}");
    }
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .https_only(true)
        .max_redirects(0)
        .timeout_global(Some(std::time::Duration::from_secs(30)))
        .build()
        .into();
    agent
        .get(URL)
        .call()
        .and_then(|mut r| r.body_mut().with_config().limit(512 * 1024).read_to_vec())
        .unwrap_or_else(|e| panic!("Could not download {URL}: {e}. {HELP}"))
}
