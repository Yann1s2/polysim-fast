//! Lower the operand stack to single-assignment Rust locals and structured
//! branches. Branches to loops continue, branches to blocks yield a result.
use super::{Module, name, result, spans::Spans, target_name, ty};
use std::fmt::Write;
use wasmparser::{BlockType, FunctionBody, Operator::*};

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Function,
    Block,
    Loop,
    If,
}

struct Frame {
    id: usize,
    base: usize,
    kind: Kind,
    value: bool,
    diverged: bool,
}

struct Emitter<'a> {
    out: &'a mut String,
    stack: Vec<usize>,
    control: Vec<Frame>,
    spans: Spans,
}

impl Emitter<'_> {
    fn pop(&mut self) -> usize {
        self.stack.pop().expect("missing operand")
    }

    fn branch(&self, depth: u32) -> String {
        let dest = &self.control[self.control.len() - 1 - depth as usize];
        let id = dest.id;
        if dest.kind == Kind::Loop {
            format!("continue 'b{id}")
        } else if dest.value {
            format!("break 'b{id} v{}", self.stack.last().unwrap())
        } else {
            format!("break 'b{id}")
        }
    }

    fn diverge(&mut self) {
        self.control.last_mut().unwrap().diverged = true;
    }

    fn begin(&mut self, id: usize, kind: Kind, ret: &str) {
        let predicate = (kind == Kind::If).then(|| self.pop());
        let value = ret != "()";
        self.control.push(Frame {
            id,
            base: self.stack.len(),
            kind,
            value,
            diverged: false,
        });
        if value {
            write!(self.out, "let v{id}: {ret} = ").unwrap();
        }
        let prefix = if kind == Kind::Loop { "loop " } else { "" };
        writeln!(self.out, "'b{id}: {prefix}{{").unwrap();
        if let Some(cond) = predicate {
            writeln!(self.out, "if v{cond} != 0 {{").unwrap();
        }
    }

    fn finish(&mut self, is_else: bool) {
        let mut scope = self.control.pop().unwrap();
        if !scope.diverged {
            if scope.kind == Kind::Loop {
                write!(self.out, "break 'b{} ", scope.id).unwrap();
            }
            if scope.value {
                let result = self.pop();
                writeln!(self.out, "v{result}").unwrap();
            }
            assert_eq!(self.stack.len(), scope.base);
        }
        self.stack.truncate(scope.base);
        if is_else {
            self.out.push_str("} else {\n");
            scope.diverged = false;
            self.control.push(scope);
        } else {
            if scope.kind == Kind::If {
                self.out.push('}');
            }
            self.out.push_str("};\n");
            if scope.kind == Kind::Function {
                if scope.value {
                    writeln!(self.out, "v{}", scope.id).unwrap();
                }
            } else if scope.value {
                self.stack.push(scope.id);
            }
        }
    }

    fn call(&mut self, m: &Module, id: usize, signature: u32, target: Option<u32>) {
        let sig = &m.types[signature as usize];
        if !sig.results().is_empty() {
            write!(self.out, "let v{id} = ").unwrap();
        }
        let sep = match target {
            Some(f) => {
                write!(self.out, "self.{}(", target_name(f)).unwrap();
                false
            }
            None => {
                let ptr = self.pop();
                write!(
                    self.out,
                    "(Self::TABLE{signature}[v{ptr} as u32 as usize])(self"
                )
                .unwrap();
                true
            }
        };
        let start = self.stack.len() - sig.params().len();
        for (i, arg) in self.stack.drain(start..).enumerate() {
            if i > 0 || sep {
                self.out.push(',');
            }
            write!(self.out, "v{arg}").unwrap();
        }
        self.out.push_str(");\n");
        if !sig.results().is_empty() {
            self.stack.push(id);
        }
    }
}

pub(super) fn emit(m: &mut Module, out: &mut String, index: u32, body: FunctionBody<'_>) {
    let sig = &m.types[m.signatures[index as usize] as usize];
    writeln!(
        out,
        "\n// Function {index}, byte offset {:#x}",
        body.range().start
    )
    .unwrap();
    if body.range().len() < 80 {
        out.push_str("#[inline]\n");
    }
    write!(out, "pub(super) fn {}(&mut self", name(index)).unwrap();
    for (i, &t) in sig.params().iter().enumerate() {
        write!(out, ",mut l{i}:{}", ty(t)).unwrap();
    }
    writeln!(out, ")->{} {{", result(sig)).unwrap();
    let mut next = sig.params().len();
    for local in body.get_locals_reader().unwrap() {
        let (count, t) = local.unwrap();
        for _ in 0..count {
            writeln!(out, "let mut l{next}:{} = Default::default();", ty(t)).unwrap();
            next += 1;
        }
    }
    let mut e = Emitter {
        out,
        stack: Vec::new(),
        control: Vec::new(),
        spans: Spans::default(),
    };
    e.begin(0, Kind::Function, result(sig));
    for (i, op) in body.get_operators_reader().unwrap().into_iter().enumerate() {
        let id = i + 1;
        macro_rules! line { ($($arg:tt)*) => { writeln!(e.out,$($arg)*).unwrap() }; }
        macro_rules! val {
            ($($arg:tt)*) => {{
                write!(e.out,"let v{id} = ").unwrap();
                write!(e.out,$($arg)*).unwrap();
                e.out.push_str(";\n");
                e.stack.push(id);
            }};
        }
        macro_rules! unary {
            ($fmt:literal) => {{
                let a = e.pop();
                val!($fmt, a);
            }};
        }
        macro_rules! binary {
            ($fmt:literal) => {{
                let b = e.pop();
                let a = e.pop();
                val!($fmt, a, b);
            }};
        }
        macro_rules! load {
            ($mem:expr,$t:ident,$to:ident) => {{
                let p = e.pop();
                let group = e.spans.access(p, id, $mem.offset + size_of::<$t>() as u64);
                val!(
                    concat!(
                        stringify!($t),
                        "::from_le_bytes(self.read_span(v{}, {}, END{})) as ",
                        stringify!($to)
                    ),
                    p,
                    $mem.offset,
                    group
                );
            }};
        }
        macro_rules! store {
            ($mem:expr,$t:ident) => {{
                let v = e.pop();
                let p = e.pop();
                let group = e.spans.access(p, id, $mem.offset + size_of::<$t>() as u64);
                line!(
                    "self.write_span(v{p}, {}, END{group}, (v{v} as {}).to_le_bytes());",
                    $mem.offset,
                    stringify!($t)
                );
            }};
        }
        let op = op.unwrap();
        if matches!(
            op,
            Block { .. }
                | Loop { .. }
                | If { .. }
                | Else
                | End
                | Unreachable
                | Return
                | Br { .. }
                | BrIf { .. }
                | BrTable { .. }
                | Call { .. }
                | CallIndirect { .. }
        ) {
            e.spans.finish(e.out);
        }
        // In the pinned build, operations 301..=902 form the GJK loop.
        // Keep both translated continuations and the loop for all other
        // shape pairs. Reason zero jumps to penetration handling (block 300).
        match (index, id) {
            (37, 301) => {
                assert!(matches!(op, Loop { .. }));
                e.out.push_str(
                    "if let Some((reason, squared)) = self.gjk_loop(l0, l1, l4) {
                        if reason == 0 { l5 = 0; break 'b300 0.0; }
                        l6 = reason;
                        l14 = squared;
                    } else {\n",
                );
            }
            (37, 903) => {
                assert!(matches!(op, LocalGet { local_index: 0 }));
                e.out.push_str("}\n");
            }
            _ => {}
        }
        match op {
            Block { blockty } | Loop { blockty } | If { blockty } => {
                let k = match op {
                    Block { .. } => Kind::Block,
                    Loop { .. } => Kind::Loop,
                    _ => Kind::If,
                };
                let ret = match blockty {
                    BlockType::Empty => "()",
                    BlockType::Type(t) => ty(t),
                    _ => panic!("unexpected block parameters"),
                };
                e.begin(id, k, ret);
            }
            Else => e.finish(true),
            End => e.finish(false),
            Unreachable => {
                line!("panic!(\"unreachable in physics function {index}\");");
                e.diverge();
            }
            Return => {
                let target = e.branch((e.control.len() - 1) as u32);
                line!("{target};");
                e.diverge();
            }
            Br { relative_depth } => {
                let target = e.branch(relative_depth);
                line!("{target};");
                e.diverge();
            }
            BrIf { relative_depth } => {
                let cond = e.pop();
                let target = e.branch(relative_depth);
                line!("if v{cond} != 0 {{ {target}; }}");
            }
            BrTable { targets } => {
                let selector = e.pop();
                line!("match v{selector} {{");
                for (slot, depth) in targets.targets().enumerate() {
                    let target = e.branch(depth.unwrap());
                    line!("{slot} => {target},");
                }
                let default = e.branch(targets.default());
                line!("_ => {default} }}");
                e.diverge();
            }
            Call { function_index: f } => e.call(m, id, m.signatures[f as usize], Some(f)),
            CallIndirect {
                type_index,
                table_index: 0,
            } => {
                m.indirect.insert(type_index);
                e.call(m, id, type_index, None);
            }
            Drop => {
                e.pop();
            }
            Select => {
                let c = e.pop();
                let b = e.pop();
                let a = e.pop();
                val!("if v{c} != 0 {{ v{a} }} else {{ v{b} }}");
            }
            LocalGet { local_index: l } => {
                e.spans.get(l, id);
                val!("l{l}");
            }
            LocalSet { local_index: l } => {
                let v = e.pop();
                e.spans.set(l, v);
                line!("l{l} = v{v};");
            }
            LocalTee { local_index: l } => {
                let v = e.stack.last().unwrap();
                e.spans.set(l, *v);
                line!("l{l} = v{v};");
            }
            GlobalGet { global_index: 0 } => val!("self.stack"),
            GlobalSet { global_index: 0 } => {
                let v = e.pop();
                line!("self.stack = v{v};");
            }
            I32Const { value } => val!("{value}i32"),
            I64Const { value } => val!("{value}i64"),
            F32Const { value } => val!("f32::from_bits({})", value.bits()),
            F64Const { value } => val!("f64::from_bits({})", value.bits()),
            I32Load { memarg } => load!(memarg, i32, i32),
            I32Load16U { memarg } => load!(memarg, u16, i32),
            I32Load16S { memarg } => load!(memarg, i16, i32),
            I32Load8U { memarg } => load!(memarg, u8, i32),
            I64Load { memarg } => load!(memarg, i64, i64),
            F32Load { memarg } => load!(memarg, f32, f32),
            F64Load { memarg } => load!(memarg, f64, f64),
            I32Store { memarg } => store!(memarg, i32),
            I32Store16 { memarg } => store!(memarg, u16),
            I32Store8 { memarg } => store!(memarg, u8),
            I64Store { memarg } => store!(memarg, i64),
            F32Store { memarg } => store!(memarg, f32),
            F64Store { memarg } => store!(memarg, f64),
            MemorySize { mem: 0 } => val!("(self.heap.len() >> 16) as i32"),
            MemoryCopy { .. } | MemoryFill { .. } => {
                let n = e.pop();
                let b = e.pop();
                let a = e.pop();
                let method = if matches!(op, MemoryCopy { .. }) {
                    "copy"
                } else {
                    "fill"
                };
                line!("self.{method}(v{a} as u32 as usize, v{b}, v{n} as u32 as usize);");
            }
            I32Add | I64Add => binary!("v{}.wrapping_add(v{})"),
            I32Sub | I64Sub => binary!("v{}.wrapping_sub(v{})"),
            I32Mul | I64Mul => binary!("v{}.wrapping_mul(v{})"),
            I32DivS => binary!("v{} / v{}"),
            I32DivU => binary!("(v{} as u32 / v{} as u32) as i32"),
            I32RemS => binary!("v{}.wrapping_rem(v{})"),
            I32RemU => binary!("(v{} as u32 % v{} as u32) as i32"),
            I32Or | I64Or => binary!("v{} | v{}"),
            I32And | I64And => binary!("v{} & v{}"),
            I32Xor | I64Xor => binary!("v{} ^ v{}"),
            I32Shl | I64Shl => binary!("v{}.wrapping_shl(v{} as u32)"),
            I32ShrS => binary!("v{}.wrapping_shr(v{} as u32)"),
            I32ShrU => binary!("(v{} as u32).wrapping_shr(v{} as u32) as i32"),
            I64ShrU => binary!("(v{} as u64).wrapping_shr(v{} as u32) as i64"),
            I32Rotl | I64Rotl => binary!("v{}.rotate_left(v{} as u32)"),
            I32Rotr => binary!("v{}.rotate_right(v{} as u32)"),
            I32Clz => unary!("v{}.leading_zeros() as i32"),
            I32Ctz => unary!("v{}.trailing_zeros() as i32"),
            I32Popcnt => unary!("v{}.count_ones() as i32"),
            I64Clz => unary!("v{}.leading_zeros() as i64"),
            I64Ctz => unary!("v{}.trailing_zeros() as i64"),
            I32Eqz | I64Eqz => unary!("(v{} == 0) as i32"),
            I32Eq | I64Eq | F32Eq | F64Eq => binary!("(v{} == v{}) as i32"),
            I32Ne | I64Ne | F32Ne => binary!("(v{} != v{}) as i32"),
            I32LtS | I64LtS | F32Lt | F64Lt => binary!("(v{} < v{}) as i32"),
            I32GtS | I64GtS | F32Gt | F64Gt => binary!("(v{} > v{}) as i32"),
            I32GeS | I64GeS | F32Ge | F64Ge => binary!("(v{} >= v{}) as i32"),
            I32LeS | I64LeS | F32Le | F64Le => binary!("(v{} <= v{}) as i32"),
            I32LtU => binary!("((v{} as u32) < v{} as u32) as i32"),
            I32LeU => binary!("(v{} as u32 <= v{} as u32) as i32"),
            I32GtU => binary!("(v{} as u32 > v{} as u32) as i32"),
            I32GeU => binary!("(v{} as u32 >= v{} as u32) as i32"),
            I64LtU => binary!("((v{} as u64) < v{} as u64) as i32"),
            I64LeU => binary!("(v{} as u64 <= v{} as u64) as i32"),
            I64GtU => binary!("(v{} as u64 > v{} as u64) as i32"),
            I32WrapI64 | I32TruncSatF32S | I32TruncSatF64S => unary!("v{} as i32"),
            I32TruncSatF32U => unary!("v{} as u32 as i32"),
            I64TruncSatF64S | I64ExtendI32S => unary!("v{} as i64"),
            I64ExtendI32U => unary!("v{} as u32 as i64"),
            F32ConvertI32S | F32DemoteF64 => unary!("v{} as f32"),
            F32ConvertI32U => unary!("v{} as u32 as f32"),
            F32ConvertI64U => unary!("v{} as u64 as f32"),
            F64PromoteF32 | F64ConvertI32S | F64ConvertI64S => unary!("v{} as f64"),
            I32ReinterpretF32 => unary!("v{}.to_bits() as i32"),
            I64ReinterpretF64 => unary!("v{}.to_bits() as i64"),
            F32ReinterpretI32 => unary!("f32::from_bits(v{} as u32)"),
            F64ReinterpretI64 => unary!("f64::from_bits(v{} as u64)"),
            F32Add | F64Add => binary!("v{} + v{}"),
            F32Sub | F64Sub => binary!("v{} - v{}"),
            F32Mul | F64Mul => binary!("v{} * v{}"),
            F32Div | F64Div => binary!("v{} / v{}"),
            F32Neg | F64Neg => unary!("-v{}"),
            F32Abs => unary!("v{}.abs()"),
            F32Floor | F64Floor => unary!("v{}.floor()"),
            F32Ceil => unary!("v{}.ceil()"),
            F32Sqrt => unary!("v{}.sqrt()"),
            F32Copysign => binary!("v{}.copysign(v{})"),
            _ => panic!("unhandled instruction {op:?} in function {index}"),
        }
    }
    assert!(e.control.is_empty());
    out.push_str("}\n");
}
