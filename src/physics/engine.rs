//! Wasmtime engine construction.

use wasmtime::{Config, Engine, OptLevel, WasmBacktraceDetails};

/// Construct a Wasmtime engine for repeated simulations. Cranelift optimizes
/// for speed and the engine skips source-level WASM backtrace details.
///
/// # Panics
/// Panics if wasmtime cannot initialise with the given config, which should
/// never happen on a supported platform.
pub fn create_engine() -> Engine {
    let mut config = Config::new();
    config.cranelift_opt_level(OptLevel::Speed);
    // Physics uses a small, fixed virtual dispatch table. Populate it once
    // during instantiation to remove lazy initialization checks in hot calls.
    config.table_lazy_init(false);
    config.wasm_backtrace_details(WasmBacktraceDetails::Disable);
    Engine::new(&config).unwrap()
}
