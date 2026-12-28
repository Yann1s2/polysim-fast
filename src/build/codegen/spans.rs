//! Group loads and stores to the same base in straight-line code. The
//! generated slice checks cover only bytes this path will actually touch.
//! A new basic block or a function call ends all groups (heap may grow).
use std::{collections::BTreeMap, fmt::Write};

#[derive(Default)]
pub(super) struct Spans {
    // Local index -> SSA origin, SSA value -> SSA origin.
    locals: BTreeMap<u32, usize>,
    aliases: BTreeMap<usize, usize>,
    limits: BTreeMap<usize, (usize, u64)>,
}

impl Spans {
    pub fn get(&mut self, local: u32, value: usize) {
        let root = *self.locals.entry(local).or_insert(value);
        self.aliases.insert(value, root);
    }

    pub fn set(&mut self, local: u32, value: usize) {
        let root = self.root(value);
        self.locals.insert(local, root);
    }

    fn root(&self, value: usize) -> usize {
        self.aliases.get(&value).copied().unwrap_or(value)
    }

    pub fn access(&mut self, value: usize, id: usize, end: u64) -> usize {
        let root = self.root(value);
        let (group, limit) = self.limits.entry(root).or_insert((id, end));
        *limit = (*limit).max(end);
        *group
    }

    pub fn finish(&mut self, out: &mut String) {
        for (id, end) in self.limits.values() {
            writeln!(out, "const END{id}: usize = {end};").unwrap();
        }
        self.locals.clear();
        self.aliases.clear();
        self.limits.clear();
    }
}
