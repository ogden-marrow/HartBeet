//! Zero-allocation parser for the Hi-Link HLK-LD2450 24 GHz mmWave radar.
//!
//! Frame layout (30 bytes total, 256000 baud, 8N1):
//! - Header: 0xAA, 0xFF, 0x03, 0x00 (4 bytes)
//! - 3 targets x 8 bytes each (24 bytes):
//!   - X (2 bytes, LE, bit 15 = sign: 1 = +, 0 = -), mm
//!   - Y (2 bytes, LE, bit 15 = sign: 1 = +, 0 = -), mm
//!   - Speed (2 bytes, LE, bit 15 = sign: 1 = +, 0 = -), cm/s
//!   - Distance resolution (2 bytes, LE), mm
//! - Footer: 0x55, 0xCC (2 bytes)

pub const FRAME_LEN: usize = 30;
pub const HEADER: [u8; 4] = [0xAA, 0xFF, 0x03, 0x00];
pub const FOOTER: [u8; 2] = [0x55, 0xCC];

#[derive(Clone, Copy, Default)]
pub struct Target {
    pub active: bool,
    pub x_mm: i16,
    pub y_mm: i16,
    pub speed_cms: i16,
}

#[derive(Clone, Copy, Default)]
pub struct RadarFrame {
    pub targets: [Target; 3],
    pub frame_count: u32,
    pub byte_count: u32,
    pub uart_errors: u32,
    pub last_bytes: [u8; 8],
}

fn decode_signed_mag(lo: u8, hi: u8) -> i16 {
    let raw = u16::from_le_bytes([lo, hi]);
    let mag = (raw & 0x7FFF) as i16;
    if raw & 0x8000 != 0 {
        mag
    } else {
        -mag
    }
}

/// Parses a 30-byte HLK-LD2450 frame. Returns `None` if header/footer don't match.
pub fn parse_frame(buf: &[u8; FRAME_LEN]) -> Option<[Target; 3]> {
    if buf[0..4] != HEADER || buf[28..30] != FOOTER {
        return None;
    }

    let mut targets = [Target::default(); 3];
    for (i, slot) in targets.iter_mut().enumerate() {
        let base = 4 + i * 8;
        let x = decode_signed_mag(buf[base], buf[base + 1]);
        let y = decode_signed_mag(buf[base + 2], buf[base + 3]);
        let speed = decode_signed_mag(buf[base + 4], buf[base + 5]);
        let res = u16::from_le_bytes([buf[base + 6], buf[base + 7]]);

        // Empty target slots are all zeros (x=0, y=0, speed=0, res=0).
        if x != 0 || y != 0 || res != 0 {
            *slot = Target {
                active: true,
                x_mm: x,
                y_mm: y,
                speed_cms: speed,
            };
        }
    }
    Some(targets)
}

/// Streaming byte-by-byte synchronizer for incoming UART bytes.
pub struct FrameSync {
    buf: [u8; FRAME_LEN],
    pos: usize,
}

impl FrameSync {
    pub const fn new() -> Self {
        Self {
            buf: [0; FRAME_LEN],
            pos: 0,
        }
    }

    /// Feeds one byte; returns `Some([Target; 3])` whenever a complete valid frame arrives.
    pub fn push(&mut self, byte: u8) -> Option<[Target; 3]> {
        if self.pos < 4 {
            if byte == HEADER[self.pos] {
                self.buf[self.pos] = byte;
                self.pos += 1;
            } else {
                self.pos = usize::from(byte == HEADER[0]);
                if self.pos == 1 {
                    self.buf[0] = HEADER[0];
                }
            }
            return None;
        }

        self.buf[self.pos] = byte;
        self.pos += 1;

        if self.pos == FRAME_LEN {
            self.pos = 0;
            return parse_frame(&self.buf);
        }
        None
    }
}
