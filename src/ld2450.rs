//! Zero-allocation parser, edge/back-lobe filter, and temporal tracker for the
//! Hi-Link HLK-LD2450 24 GHz mmWave radar.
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
pub const MAX_TARGETS: usize = 3;

// Spatial edge-rejection & back-lobe filter constants (pure integer math).
/// Reject anything behind the sensor (y <= 0) or immediate near-field clutter (< 12 cm).
pub const MIN_Y_MM: i16 = 120;
/// Reject multipath ghosts beyond the LD2450's reliable forward range (6.0 m).
pub const MAX_RANGE_MM: i32 = 6_000;
/// Reject targets outside +-55 deg azimuth (tan(55 deg) ~= 1.428 -> 143 / 100).
pub const MAX_ANGLE_TAN_NUM: i32 = 143;
pub const MAX_ANGLE_TAN_DEN: i32 = 100;
/// Reject impossible speed spikes (> 5.0 m/s indoors).
pub const MAX_SPEED_CMS: i16 = 500;

// Temporal tracking constants (at ~10 Hz LD2450 frame rate).
/// Consecutive valid hits required before showing a new target (~200 ms).
pub const CONFIRM_HITS: u8 = 2;
/// Missed frames before dropping a confirmed target (~300 ms coasting).
pub const MAX_MISSES: u8 = 3;
/// Nearest-neighbor match radius across frame slot swaps (1.2 m).
pub const MATCH_DIST_MM: i32 = 1_200;

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct Target {
    pub active: bool,
    pub x_mm: i16,
    pub y_mm: i16,
    pub speed_cms: i16,
}

#[derive(Clone, Copy, Default)]
pub struct RadarFrame {
    pub targets: [Target; MAX_TARGETS],
    pub frame_count: u32,
    pub byte_count: u32,
    pub uart_errors: u32,
    pub rejected_count: u32,
    pub last_bytes: [u8; 8],
}

#[inline]
pub fn decode_signed_mag(lo: u8, hi: u8) -> i16 {
    let raw = u16::from_le_bytes([lo, hi]);
    let mag = (raw & 0x7FFF) as i16;
    if raw & 0x8000 != 0 {
        mag
    } else {
        -mag
    }
}

/// Returns `true` if a decoded target passes forward-cone, range, and speed checks.
///
/// Rejects:
/// - Negative/zero Y (back-lobe ghosts detected behind the PCB)
/// - Near-field self-clutter (`y < MIN_Y_MM`)
/// - Far-range multipath ghosts (`x^2 + y^2 > MAX_RANGE_MM^2`)
/// - Edge/side-lobe ghosts outside +-55 deg (`|x| * 100 > y * 143`)
/// - Impossible velocity spikes (`|speed| > MAX_SPEED_CMS`)
#[inline]
pub fn is_valid_target(t: Target) -> bool {
    if !t.active || t.y_mm < MIN_Y_MM {
        return false;
    }
    if t.speed_cms.saturating_abs() > MAX_SPEED_CMS {
        return false;
    }
    let x = t.x_mm as i32;
    let y = t.y_mm as i32;
    let abs_x = x.abs();

    // Angular cone check: |x| / y <= tan(55 deg)
    if abs_x * MAX_ANGLE_TAN_DEN > y * MAX_ANGLE_TAN_NUM {
        return false;
    }

    // Euclidean range check: x^2 + y^2 <= MAX_RANGE_MM^2
    let dist_sq = x * x + y * y;
    dist_sq <= MAX_RANGE_MM * MAX_RANGE_MM
}

/// Parses a 30-byte HLK-LD2450 frame, applying spatial edge/back-lobe rejection.
/// Returns `(filtered_targets, rejected_count)`, or `None` if header/footer don't match.
pub fn parse_frame_filtered(buf: &[u8; FRAME_LEN]) -> Option<([Target; MAX_TARGETS], u32)> {
    if buf[0..4] != HEADER || buf[28..30] != FOOTER {
        return None;
    }

    let mut targets = [Target::default(); MAX_TARGETS];
    let mut rejected = 0u32;

    for (i, slot) in targets.iter_mut().enumerate() {
        let base = 4 + i * 8;
        let x = decode_signed_mag(buf[base], buf[base + 1]);
        let y = decode_signed_mag(buf[base + 2], buf[base + 3]);
        let speed = decode_signed_mag(buf[base + 4], buf[base + 5]);
        let res = u16::from_le_bytes([buf[base + 6], buf[base + 7]]);

        // Empty target slots are all zeros.
        if x == 0 && y == 0 && res == 0 {
            continue;
        }

        let candidate = Target {
            active: true,
            x_mm: x,
            y_mm: y,
            speed_cms: speed,
        };

        if is_valid_target(candidate) {
            *slot = candidate;
        } else {
            rejected += 1;
        }
    }

    Some((targets, rejected))
}

#[derive(Clone, Copy, Default)]
struct TrackSlot {
    used: bool,
    confirmed: bool,
    hits: u8,
    misses: u8,
    x_mm: i16,
    y_mm: i16,
    speed_cms: i16,
}

/// Fixed-point temporal tracker providing:
/// - 1-frame multipath spike rejection (requires `CONFIRM_HITS` consecutive frames)
/// - Short miss coasting (`MAX_MISSES` frames) to eliminate flicker
/// - Nearest-neighbor matching across LD2450 slot swaps
/// - EMA smoothing (alpha = 5/8 = 0.625) for responsive yet steady blips
pub struct Tracker {
    slots: [TrackSlot; MAX_TARGETS],
}

impl Tracker {
    pub const fn new() -> Self {
        Self {
            slots: [TrackSlot {
                used: false,
                confirmed: false,
                hits: 0,
                misses: 0,
                x_mm: 0,
                y_mm: 0,
                speed_cms: 0,
            }; MAX_TARGETS],
        }
    }

    /// Updates tracker with spatially-filtered detections from one frame and returns
    /// the confirmed, smoothed targets.
    pub fn update(&mut self, detections: &[Target; MAX_TARGETS]) -> [Target; MAX_TARGETS] {
        let mut matched_det = [false; MAX_TARGETS];
        let mut matched_slot = [false; MAX_TARGETS];
        let match_dist_sq = MATCH_DIST_MM * MATCH_DIST_MM;

        // Greedy nearest-neighbor association between existing tracks and new detections.
        for _ in 0..MAX_TARGETS {
            let mut best_dist = match_dist_sq + 1;
            let mut best_pair: Option<(usize, usize)> = None;

            for (si, slot) in self.slots.iter().enumerate() {
                if !slot.used || matched_slot[si] {
                    continue;
                }
                for (di, det) in detections.iter().enumerate() {
                    if !det.active || matched_det[di] {
                        continue;
                    }
                    let dx = det.x_mm as i32 - slot.x_mm as i32;
                    let dy = det.y_mm as i32 - slot.y_mm as i32;
                    let d2 = dx * dx + dy * dy;
                    if d2 <= match_dist_sq && d2 < best_dist {
                        best_dist = d2;
                        best_pair = Some((si, di));
                    }
                }
            }

            if let Some((si, di)) = best_pair {
                matched_slot[si] = true;
                matched_det[di] = true;
                let det = detections[di];
                let slot = &mut self.slots[si];
                // EMA: new = (old * 3 + raw * 5) / 8
                slot.x_mm = ((slot.x_mm as i32 * 3 + det.x_mm as i32 * 5) / 8) as i16;
                slot.y_mm = ((slot.y_mm as i32 * 3 + det.y_mm as i32 * 5) / 8) as i16;
                slot.speed_cms = ((slot.speed_cms as i32 * 3 + det.speed_cms as i32 * 5) / 8) as i16;
                slot.hits = slot.hits.saturating_add(1);
                slot.misses = 0;
                if slot.hits >= CONFIRM_HITS {
                    slot.confirmed = true;
                }
            } else {
                break;
            }
        }

        // Age unmatched existing tracks.
        for (si, slot) in self.slots.iter_mut().enumerate() {
            if slot.used && !matched_slot[si] {
                if !slot.confirmed {
                    // Unconfirmed 1-frame spike: drop immediately.
                    *slot = TrackSlot::default();
                } else {
                    slot.misses = slot.misses.saturating_add(1);
                    if slot.misses > MAX_MISSES {
                        *slot = TrackSlot::default();
                    }
                }
            }
        }

        // Spawn tentative tracks for unmatched valid detections.
        for (di, det) in detections.iter().enumerate() {
            if !det.active || matched_det[di] {
                continue;
            }
            if let Some(empty) = self.slots.iter_mut().find(|s| !s.used) {
                *empty = TrackSlot {
                    used: true,
                    confirmed: CONFIRM_HITS <= 1,
                    hits: 1,
                    misses: 0,
                    x_mm: det.x_mm,
                    y_mm: det.y_mm,
                    speed_cms: det.speed_cms,
                };
            }
        }

        let mut out = [Target::default(); MAX_TARGETS];
        let mut out_idx = 0;
        for slot in &self.slots {
            if slot.used && slot.confirmed && out_idx < MAX_TARGETS {
                out[out_idx] = Target {
                    active: true,
                    x_mm: slot.x_mm,
                    y_mm: slot.y_mm,
                    speed_cms: slot.speed_cms,
                };
                out_idx += 1;
            }
        }
        out
    }
}

/// Streaming byte-by-byte synchronizer with embedded-header resync on corrupted frames.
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

    /// Feeds one byte; returns `Some((targets, rejected))` on each valid frame.
    pub fn push(&mut self, byte: u8) -> Option<([Target; MAX_TARGETS], u32)> {
        if self.pos < 4 {
            if byte == HEADER[self.pos] {
                self.buf[self.pos] = byte;
                self.pos += 1;
            } else if byte == HEADER[0] {
                self.buf[0] = HEADER[0];
                self.pos = 1;
            } else {
                self.pos = 0;
            }
            return None;
        }

        self.buf[self.pos] = byte;
        self.pos += 1;

        if self.pos == FRAME_LEN {
            if let Some(parsed) = parse_frame_filtered(&self.buf) {
                self.pos = 0;
                return Some(parsed);
            }
            // Footer mismatch: rescan buffered bytes for a real header starting at offset >= 1
            // so we don't drop a valid frame that started inside a corrupted packet.
            let mut next_pos = 0;
            for start in 1..FRAME_LEN {
                let rem = FRAME_LEN - start;
                let check = rem.min(HEADER.len());
                if self.buf[start..start + check] == HEADER[..check] {
                    self.buf.copy_within(start..FRAME_LEN, 0);
                    next_pos = rem;
                    break;
                }
            }
            self.pos = next_pos;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode_signed_mag(val: i16) -> [u8; 2] {
        if val >= 0 {
            ((val as u16) | 0x8000).to_le_bytes()
        } else {
            ((-val) as u16).to_le_bytes()
        }
    }

    fn make_frame(targets: &[(i16, i16, i16, u16)]) -> [u8; FRAME_LEN] {
        let mut buf = [0u8; FRAME_LEN];
        buf[0..4].copy_from_slice(&HEADER);
        for (i, &(x, y, speed, res)) in targets.iter().take(3).enumerate() {
            let base = 4 + i * 8;
            buf[base..base + 2].copy_from_slice(&encode_signed_mag(x));
            buf[base + 2..base + 4].copy_from_slice(&encode_signed_mag(y));
            buf[base + 4..base + 6].copy_from_slice(&encode_signed_mag(speed));
            buf[base + 6..base + 8].copy_from_slice(&res.to_le_bytes());
        }
        buf[28..30].copy_from_slice(&FOOTER);
        buf
    }

    #[test]
    fn rejects_behind_sensor_and_far_and_edge_targets() {
        let frame = make_frame(&[
            (0, -1500, 0, 750),   // behind sensor (negative Y)
            (0, 6500, 0, 750),    // beyond 6.0 m max range
            (2000, 1000, 0, 750), // >55 deg azimuth edge ghost
        ]);
        let (targets, rejected) = parse_frame_filtered(&frame).unwrap();
        assert_eq!(rejected, 3);
        assert!(targets.iter().all(|t| !t.active));
    }

    #[test]
    fn accepts_valid_forward_target_and_rejects_impossible_speed() {
        let frame = make_frame(&[
            (-350, 1800, 20, 750),
            (0, 1500, 900, 750), // >500 cm/s spike
        ]);
        let (targets, rejected) = parse_frame_filtered(&frame).unwrap();
        assert_eq!(rejected, 1);
        assert!(targets[0].active);
        assert_eq!(targets[0].x_mm, -350);
        assert_eq!(targets[0].y_mm, 1800);
        assert!(!targets[1].active);
    }

    #[test]
    fn resyncs_on_embedded_header_after_corrupt_footer() {
        let real = make_frame(&[(100, 1000, 0, 750)]);
        let mut sync = FrameSync::new();
        // Feed a partial bogus frame starting with HEADER, then a real frame 6 bytes in.
        assert!(sync.push(HEADER[0]).is_none());
        assert!(sync.push(HEADER[1]).is_none());
        assert!(sync.push(HEADER[2]).is_none());
        assert!(sync.push(HEADER[3]).is_none());
        assert!(sync.push(0x99).is_none());
        assert!(sync.push(0x88).is_none());

        let mut got = None;
        for &b in &real {
            if let Some(res) = sync.push(b) {
                got = Some(res);
            }
        }
        let (targets, rejected) = got.expect("should resync immediately onto embedded valid frame");
        assert_eq!(rejected, 0);
        assert!(targets[0].active);
        assert_eq!(targets[0].y_mm, 1000);
    }

    #[test]
    fn tracker_filters_single_frame_spike_and_smooths_real_target() {
        let mut tracker = Tracker::new();
        let empty = [Target::default(); MAX_TARGETS];
        let spike = [
            Target { active: true, x_mm: 500, y_mm: 2000, speed_cms: 0 },
            Target::default(),
            Target::default(),
        ];
        // 1-frame spike is suppressed.
        assert!(tracker.update(&spike).iter().all(|t| !t.active));
        assert!(tracker.update(&empty).iter().all(|t| !t.active));

        // 2 consecutive frames confirm the target and apply EMA smoothing.
        let p1 = [
            Target { active: true, x_mm: 100, y_mm: 1000, speed_cms: 0 },
            Target::default(),
            Target::default(),
        ];
        let p2 = [
            Target { active: true, x_mm: 180, y_mm: 1080, speed_cms: 16 },
            Target::default(),
            Target::default(),
        ];
        assert!(tracker.update(&p1).iter().all(|t| !t.active));
        let out = tracker.update(&p2);
        assert!(out[0].active);
        assert_eq!(out[0].x_mm, 150);
        assert_eq!(out[0].y_mm, 1050);

        // Coasts across short dropouts without flickering off.
        assert!(tracker.update(&empty)[0].active);
        assert!(tracker.update(&empty)[0].active);
        assert!(tracker.update(&empty)[0].active);
        // Drops after MAX_MISSES + 1 missed frames.
        assert!(!tracker.update(&empty)[0].active);
    }
}
