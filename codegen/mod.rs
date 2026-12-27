//! Ahead-of-time translation for the pinned wasm32 physics build.
//! Each function becomes a regular Rust method. No bytecode or dispatch
//! loop remains. Static function tables keep C++ virtual calls typed.
mod function;
mod spans;
use std::{collections::BTreeSet, fmt::Write};
use wasmparser::{
    ConstExpr, DataKind, ElementItems, ElementKind, FuncType, Operator, Parser, Payload, TypeRef,
    ValType,
};

#[derive(Default)]
struct Module {
    types: Vec<FuncType>,
    signatures: Vec<u32>,
    table: Vec<Option<u32>>,
    indirect: BTreeSet<u32>,
}

fn ty(t: ValType) -> &'static str {
    match t {
        ValType::I32 => "i32",
        ValType::I64 => "i64",
        ValType::F32 => "f32",
        ValType::F64 => "f64",
        _ => panic!("unexpected value type {t:?}"),
    }
}

fn result(sig: &FuncType) -> &'static str {
    match sig.results() {
        [] => "()",
        [t] => ty(*t),
        _ => panic!("multi-value result"),
    }
}

fn constant(expr: ConstExpr<'_>) -> usize {
    let Operator::I32Const { value } = expr.get_operators_reader().read().unwrap() else {
        panic!("expected constant initializer")
    };
    value as usize
}

// Preserve the unmodified methods for fallback paths and differential tests.
fn target_name(index: u32) -> String {
    match index {
        77 => "simplex".into(),
        80 => "support".into(),
        151 => "raycast".into(),
        _ => name(index),
    }
}

fn name(index: u32) -> String {
    match index {
        0 => "throw_exception",
        1 => "exit",
        2 => "notify_growth",
        3 => "set_timeout",
        4 => "abort",
        5 => "resize",
        6 => "fd_write",
        7 => "now",
        8 => "assert_fail",
        9 => "free",
        10 => "malloc",
        289 => "update_car_model",
        290 => "test_determinism",
        291 => "init_car_collision_shape",
        292 => "delete_car_model",
        293 => "create_car_model",
        294 => "add_track_part_config",
        557 => "construct",
        _ => return format!("f{index}"),
    }
    .into()
}

impl Module {
    fn tables(&self, out: &mut String) {
        for &id in &self.indirect {
            let sig = &self.types[id as usize];
            let ret = result(sig);
            let params = sig
                .params()
                .iter()
                .map(|&t| format!(", _: {}", ty(t)))
                .collect::<String>();
            let args = sig
                .params()
                .iter()
                .map(|&t| format!(", {}", ty(t)))
                .collect::<String>();
            writeln!(
                out,
                "fn trap{id}(&mut self{params})->{ret} {{ panic!(\"invalid indirect call\") }}"
            )
            .unwrap();
            writeln!(
                out,
                "pub(super) const TABLE{id}: [fn(&mut Core{args})->{ret}; {}] = [",
                self.table.len()
            )
            .unwrap();
            for &item in &self.table {
                if let Some(index) = item.filter(|&f| self.signatures[f as usize] == id) {
                    write!(out, "Core::{},", target_name(index)).unwrap();
                } else {
                    write!(out, "Core::trap{id},").unwrap();
                }
            }
            writeln!(out, "];").unwrap();
        }
    }
}

pub fn translate(bytes: &[u8]) -> String {
    let mut m = Module::default();
    let mut out =
        String::from("// Native PolyTrack physics. Generated locally by codegen/.\nimpl Core {\n");
    let mut init = String::from("pub(super) fn initialize(&mut self) {\n");
    let mut function_index = 0;
    for section in Parser::new(0).parse_all(bytes) {
        match section.unwrap() {
            Payload::TypeSection(r) => {
                m.types = r.into_iter_err_on_gc_types().map(Result::unwrap).collect();
            }
            Payload::ImportSection(r) => {
                for import in r.into_imports() {
                    let TypeRef::Func(id) = import.unwrap().ty else {
                        panic!("non-function import")
                    };
                    m.signatures.push(id);
                    function_index += 1;
                }
                assert_eq!(function_index, 9);
            }
            Payload::FunctionSection(r) => m.signatures.extend(r.into_iter().map(Result::unwrap)),
            Payload::TableSection(r) => {
                for table in r {
                    m.table.resize(table.unwrap().ty.initial as usize, None);
                }
            }
            Payload::ElementSection(r) => {
                for element in r {
                    let e = element.unwrap();
                    let ElementKind::Active { offset_expr, .. } = e.kind else {
                        panic!("passive table")
                    };
                    let ElementItems::Functions(items) = e.items else {
                        panic!("table expressions")
                    };
                    let start = constant(offset_expr);
                    for (i, f) in items.into_iter().enumerate() {
                        m.table[start + i] = Some(f.unwrap());
                    }
                }
            }
            Payload::MemorySection(r) => {
                for mem in r {
                    let mem = mem.unwrap();
                    writeln!(
                        out,
                        "pub(super) const INITIAL:usize={}; pub(super) const MAX:usize={};",
                        mem.initial * 65536,
                        mem.maximum.unwrap() * 65536
                    )
                    .unwrap();
                }
            }
            Payload::GlobalSection(r) => {
                assert_eq!(r.count(), 1);
                let g = r.into_iter().next().unwrap().unwrap();
                writeln!(init, "self.stack = {};", constant(g.init_expr)).unwrap();
            }
            Payload::CodeSectionEntry(body) => {
                function::emit(&mut m, &mut out, function_index, body);
                function_index += 1;
            }
            Payload::DataSection(r) => {
                for seg in r {
                    let d = seg.unwrap();
                    let DataKind::Active { offset_expr, .. } = d.kind else {
                        panic!("passive data")
                    };
                    let start = constant(offset_expr);
                    write!(
                        init,
                        "self.heap[{}..{}].copy_from_slice(b\"",
                        start,
                        start + d.data.len()
                    )
                    .unwrap();
                    for b in d.data {
                        write!(init, "\\x{b:02x}").unwrap();
                    }
                    writeln!(init, "\");").unwrap();
                }
            }
            Payload::Version { .. }
            | Payload::End(_)
            | Payload::ExportSection(_)
            | Payload::DataCountSection { .. }
            | Payload::CodeSectionStart { .. } => (),
            _ => panic!("unexpected section in physics module"),
        }
    }
    assert_eq!(function_index as usize, m.signatures.len());
    assert_eq!(function_index, 558);
    m.tables(&mut out);
    out.push_str(&init);
    out.push_str("self.construct();\n}\n}\n");
    out
}
