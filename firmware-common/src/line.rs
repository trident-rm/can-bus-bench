pub const LINE_BYTES: usize = 384;

#[derive(Clone, Copy)]
pub struct Line {
    bytes: [u8; LINE_BYTES],
    len: u16,
    overflow: bool,
}

impl Line {
    pub fn as_str(&self) -> Option<&str> {
        if self.overflow {
            return None;
        }
        core::str::from_utf8(&self.bytes[..usize::from(self.len)]).ok()
    }
}

pub struct LineReader {
    backspace: bool,
    bytes: [u8; LINE_BYTES],
    len: usize,
    overflow: bool,
}

impl LineReader {
    pub const fn new(backspace: bool) -> Self {
        Self {
            backspace,
            bytes: [0; LINE_BYTES],
            len: 0,
            overflow: false,
        }
    }

    pub fn feed(&mut self, byte: u8) -> Option<Line> {
        match byte {
            b'\r' | b'\n' => {
                if self.len == 0 && !self.overflow {
                    return None;
                }
                let mut bytes = [0; LINE_BYTES];
                bytes[..self.len].copy_from_slice(&self.bytes[..self.len]);
                let line = Line {
                    bytes,
                    len: self.len as u16,
                    overflow: self.overflow,
                };
                self.len = 0;
                self.overflow = false;
                Some(line)
            }
            0x08 | 0x7f if self.backspace => {
                self.len = self.len.saturating_sub(1);
                None
            }
            _ => {
                if self.len < self.bytes.len() {
                    self.bytes[self.len] = byte;
                    self.len += 1;
                } else {
                    self.overflow = true;
                }
                None
            }
        }
    }
}
