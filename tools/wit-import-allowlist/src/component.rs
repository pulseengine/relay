//! Read the top-level imports of a WebAssembly component binary.
//!
//! Only the outermost component's import sections (section id 10) are read:
//! those are the imports a host must satisfy. Imports of nested components
//! and core modules are wired inside the component and are not host
//! imports. Encoding: the component-model binary format (Binary.md),
//! `importname'` and `externdesc`.

#[derive(Debug, PartialEq, Eq)]
pub enum ParseError {
    NotWasm,
    CoreModule,
    UnknownLayer(u16),
    Truncated,
    BadUtf8,
    UnknownImportNameTag(u8),
    UnknownExternDesc(u8),
    UnknownBound(u8),
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ParseError::NotWasm => write!(f, "not a WebAssembly binary (bad magic)"),
            ParseError::CoreModule => write!(f, "a core module, not a component"),
            ParseError::UnknownLayer(l) => write!(f, "unknown binary layer {l}"),
            ParseError::Truncated => write!(f, "truncated binary"),
            ParseError::BadUtf8 => write!(f, "import name is not UTF-8"),
            ParseError::UnknownImportNameTag(t) => write!(f, "unknown import name tag 0x{t:02x}"),
            ParseError::UnknownExternDesc(t) => write!(f, "unknown extern descriptor 0x{t:02x}"),
            ParseError::UnknownBound(t) => write!(f, "unknown type or value bound 0x{t:02x}"),
        }
    }
}

struct Reader<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn byte(&mut self) -> Result<u8, ParseError> {
        let v = *self.b.get(self.pos).ok_or(ParseError::Truncated)?;
        self.pos += 1;
        Ok(v)
    }

    fn u32(&mut self) -> Result<u32, ParseError> {
        let mut result: u64 = 0;
        let mut shift = 0;
        loop {
            let byte = self.byte()?;
            result |= u64::from(byte & 0x7f) << shift;
            if byte & 0x80 == 0 {
                return u32::try_from(result).map_err(|_| ParseError::Truncated);
            }
            shift += 7;
            if shift > 35 {
                return Err(ParseError::Truncated);
            }
        }
    }

    /// Skip one LEB128 value of any width (a valtype is an s33).
    fn skip_leb(&mut self) -> Result<(), ParseError> {
        for _ in 0..5 {
            if self.byte()? & 0x80 == 0 {
                return Ok(());
            }
        }
        Err(ParseError::Truncated)
    }

    fn bytes(&mut self, n: usize) -> Result<&'a [u8], ParseError> {
        let end = self.pos.checked_add(n).ok_or(ParseError::Truncated)?;
        let s = self.b.get(self.pos..end).ok_or(ParseError::Truncated)?;
        self.pos = end;
        Ok(s)
    }

    fn name(&mut self) -> Result<String, ParseError> {
        let n = self.u32()? as usize;
        let s = self.bytes(n)?;
        String::from_utf8(s.to_vec()).map_err(|_| ParseError::BadUtf8)
    }
}

/// The top-level import names of a component, in binary order.
pub fn top_level_imports(wasm: &[u8]) -> Result<Vec<String>, ParseError> {
    if wasm.len() < 8 || &wasm[0..4] != b"\0asm" {
        return Err(ParseError::NotWasm);
    }
    let layer = u16::from_le_bytes([wasm[6], wasm[7]]);
    match layer {
        0 => return Err(ParseError::CoreModule),
        1 => {}
        l => return Err(ParseError::UnknownLayer(l)),
    }
    let mut r = Reader { b: wasm, pos: 8 };
    let mut out = Vec::new();
    while r.pos < wasm.len() {
        let id = r.byte()?;
        let size = r.u32()? as usize;
        let body = r.bytes(size)?;
        if id == 10 {
            read_import_section(body, &mut out)?;
        }
    }
    Ok(out)
}

fn read_import_section(body: &[u8], out: &mut Vec<String>) -> Result<(), ParseError> {
    let mut r = Reader { b: body, pos: 0 };
    let count = r.u32()?;
    for _ in 0..count {
        let name = match r.byte()? {
            0x00 => r.name()?,
            0x01 => {
                let n = r.name()?;
                let _version_suffix = r.name()?;
                n
            }
            t => return Err(ParseError::UnknownImportNameTag(t)),
        };
        skip_extern_desc(&mut r)?;
        out.push(name);
    }
    Ok(())
}

fn skip_extern_desc(r: &mut Reader<'_>) -> Result<(), ParseError> {
    match r.byte()? {
        // core module: 0x00 0x11 typeidx
        0x00 => {
            r.byte()?;
            r.u32()?;
        }
        // func, component, instance: typeidx
        0x01 | 0x04 | 0x05 => {
            r.u32()?;
        }
        // value: valuebound
        0x02 => match r.byte()? {
            0x00 => {
                r.u32()?;
            }
            0x01 => r.skip_leb()?,
            t => return Err(ParseError::UnknownBound(t)),
        },
        // type: typebound
        0x03 => match r.byte()? {
            0x00 => {
                r.u32()?;
            }
            0x01 => {}
            t => return Err(ParseError::UnknownBound(t)),
        },
        t => return Err(ParseError::UnknownExternDesc(t)),
    }
    Ok(())
}
