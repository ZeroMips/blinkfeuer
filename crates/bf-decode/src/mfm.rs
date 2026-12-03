//! MFM floppy decoder: the read data line of a floppy drive turned into bytes, IBM sector ID and data
//! records with their CRCs, and (optionally) index pulses with the spindle speed.
//!
//! Like a floppy controller's data separator (and the `mfm_quantize.v` PLL of floppy-fun), a bit cell
//! clock runs along with the data: every flux transition is assigned to the nearest cell boundary and
//! the clock is pulled half way towards it. Measuring each interval on its own would count the shift of
//! one transition twice, which on inner tracks (peak shift) makes sectors unreadable.

use crate::{bit, flag, format_value, Annotation, Decoder, Format, Kind};

/// The A1 sync mark with a missing clock bit.
pub const A1_SYNC: u16 = 0x4489;
/// The C2 sync mark (before the index address mark).
pub const C2_SYNC: u16 = 0x5224;

/// Common data rates (bit/s) and what uses them.
pub const RATES: [(f64, &str); 4] = [
    (250e3, "250 kbit/s: DD 3.5\" / 5.25\""),
    (300e3, "300 kbit/s: DD disk in a 360 rpm drive"),
    (500e3, "500 kbit/s: HD 3.5\" / 5.25\""),
    (1e6, "1 Mbit/s: ED 3.5\""),
];

/// [`Annotation::bits`] of a [`Kind::MfmData`] record: the ID record before it was read.
pub const HAS_ID: u8 = 1;
/// [`Annotation::bits`] of a [`Kind::MfmData`] record: deleted data mark.
pub const DELETED: u8 = 2;

/// CRC-CCITT (polynomial 0x1021) as used by IBM floppy formats, one byte at a time. Start at 0xFFFF
/// and include the sync bytes.
pub fn crc16(mut crc: u16, byte: u8) -> u16 {
    crc ^= (byte as u16) << 8;
    for _ in 0..8 {
        crc = if crc & 0x8000 != 0 {
            (crc << 1) ^ 0x1021
        } else {
            crc << 1
        };
    }
    crc
}

/// Settings of the MFM decoder.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MfmConfig {
    /// Channel of the read data line.
    pub data: u8,
    /// Channel of the index line, if wired.
    pub index: Option<u8>,
    /// Data rate in bit/s (a bit cell of the MFM stream is half a data bit).
    pub rate: f64,
    /// Read data and index pulses are low (the drive's open-collector outputs).
    pub active_low: bool,
}

impl Default for MfmConfig {
    fn default() -> Self {
        Self {
            data: 0,
            index: None,
            rate: 500e3,
            active_low: true,
        }
    }
}

#[derive(Clone, Copy)]
enum Rec {
    Hunt,
    Syncs {
        n: u8,
        start: u64,
        crc: u16,
        c2: bool,
    },
    Id {
        start: u64,
        crc: u16,
        pos: u8,
        buf: [u8; 6],
        crc_start: u64,
    },
    Data {
        start: u64,
        crc: u16,
        len: u32,
        got: u32,
        payload_start: u64,
        crc_start: u64,
        read: u16,
        tag: u8,
        id: u32,
    },
}

/// The MFM decoder. Lanes: bytes, fields, records, index.
pub struct Mfm {
    cfg: MfmConfig,
    primed: bool,
    prev: u32,
    nominal: f64,
    period: f64,
    rate: f64,
    clock: Option<f64>,
    shift: u16,
    times: [f64; 16],
    ti: usize,
    aligned: bool,
    nbits: u8,
    rec: Rec,
    /// The last ID record: packed CHRN, end sample, CRC ok.
    last_id: Option<(u32, u64, bool)>,
    last_end: u64,
    /// The transition being processed: nothing decoded ends after it.
    now: u64,
    idx_start: Option<u64>,
    idx_prev: Option<u64>,
}

/// Pack cylinder, head, sector and size code.
pub fn chrn(c: u8, h: u8, r: u8, n: u8) -> u32 {
    (c as u32) << 24 | (h as u32) << 16 | (r as u32) << 8 | n as u32
}

impl Mfm {
    /// A decoder with these settings.
    pub fn new(cfg: MfmConfig) -> Self {
        Self {
            cfg,
            primed: false,
            prev: 0,
            nominal: 1.0,
            period: 1.0,
            rate: 1.0,
            clock: None,
            shift: 0,
            times: [0.0; 16],
            ti: 0,
            aligned: false,
            nbits: 0,
            rec: Rec::Hunt,
            last_id: None,
            last_end: 0,
            now: 0,
            idx_start: None,
            idx_prev: None,
        }
    }

    /// Its settings.
    pub fn config(&self) -> &MfmConfig {
        &self.cfg
    }

    fn active(&self, state: u32, ch: u8) -> bool {
        bit(state, ch) != self.cfg.active_low
    }

    #[allow(clippy::too_many_arguments)]
    fn ann(
        &mut self,
        start: u64,
        end: u64,
        value: u32,
        lane: u8,
        kind: Kind,
        bits: u8,
        flags: u8,
        out: &mut Vec<Annotation>,
    ) {
        out.push(Annotation {
            start,
            end: end.max(start + 1),
            value,
            lane,
            kind,
            bits,
            flags,
        });
    }

    /// The record in progress ends early (lost sync or a new sync mark).
    fn abort(&mut self, t: u64, out: &mut Vec<Annotation>) {
        match self.rec {
            Rec::Id {
                start, buf, pos, ..
            } if pos > 0 => {
                let v = chrn(buf[0], buf[1], buf[2], buf[3]);
                self.ann(start, t, v, 2, Kind::MfmId, 0, flag::INCOMPLETE, out);
            }
            Rec::Data {
                start,
                got,
                payload_start,
                tag,
                id,
                ..
            } => {
                if got > 0 {
                    self.ann(
                        payload_start,
                        t,
                        got,
                        1,
                        Kind::MfmPayload,
                        0,
                        flag::INCOMPLETE,
                        out,
                    );
                }
                self.ann(start, t, id, 2, Kind::MfmData, tag, flag::INCOMPLETE, out);
            }
            _ => {}
        }
        self.rec = Rec::Hunt;
        self.aligned = false;
    }

    fn sync(&mut self, word: u16, start: u64, end: u64, out: &mut Vec<Annotation>) {
        let c2 = word == C2_SYNC;
        let byte = if c2 { 0xC2 } else { 0xA1 };
        match self.rec {
            Rec::Syncs {
                ref mut n,
                ref mut crc,
                c2: ref mut was,
                ..
            } => {
                *n += 1;
                *crc = crc16(*crc, byte);
                *was |= c2;
            }
            _ => {
                self.abort(start, out);
                self.rec = Rec::Syncs {
                    n: 1,
                    start,
                    crc: crc16(0xFFFF, byte),
                    c2,
                };
            }
        }
        self.aligned = true;
        self.nbits = 0;
        self.ann(start, end, byte as u32, 0, Kind::MfmSync, 8, 0, out);
    }

    fn byte(&mut self, b: u8, start: u64, end: u64, out: &mut Vec<Annotation>) {
        self.ann(start, end, b as u32, 0, Kind::Data, 8, 0, out);
        match self.rec {
            Rec::Hunt => self.aligned = false,
            Rec::Syncs {
                start: s0, crc, c2, ..
            } => {
                self.ann(start, end, b as u32, 1, Kind::MfmMark, 8, 0, out);
                let crc = crc16(crc, b);
                self.rec = match (b, c2) {
                    (0xFE, false) => Rec::Id {
                        start: s0,
                        crc,
                        pos: 0,
                        buf: [0; 6],
                        crc_start: 0,
                    },
                    (0xF8..=0xFB, false) => {
                        // The ID record right before (within ~60 bytes) gives the size and the sector.
                        let near = self.last_id.filter(|&(_, e, _)| {
                            start.saturating_sub(e) as f64 <= 60.0 * 16.0 * self.period
                        });
                        let (id, tag) = near.map_or((0, 0), |(v, _, _)| (v, HAS_ID));
                        let n = near.map_or(2, |(v, _, _)| v & 0xFF);
                        let tag = tag | if b <= 0xF9 { DELETED } else { 0 };
                        Rec::Data {
                            start: s0,
                            crc,
                            len: if n <= 7 { 128 << n } else { 512 },
                            got: 0,
                            payload_start: end,
                            crc_start: 0,
                            read: 0,
                            tag,
                            id,
                        }
                    }
                    _ => {
                        self.aligned = false;
                        Rec::Hunt
                    }
                };
            }
            Rec::Id {
                start: s0,
                ref mut crc,
                ref mut pos,
                ref mut buf,
                ref mut crc_start,
            } => {
                buf[*pos as usize] = b;
                let p = *pos;
                *pos += 1;
                let kinds = [
                    Kind::MfmTrack,
                    Kind::MfmHead,
                    Kind::MfmSector,
                    Kind::MfmSize,
                ];
                if p < 4 {
                    *crc = crc16(*crc, b);
                    let k = kinds[p as usize];
                    self.ann(start, end, b as u32, 1, k, 8, 0, out);
                } else if p == 4 {
                    *crc_start = start;
                } else {
                    let (calc, cs, v) = (*crc, *crc_start, *buf);
                    let read = (v[4] as u16) << 8 | v[5] as u16;
                    let f = if read == calc { 0 } else { flag::CHECKSUM };
                    self.ann(cs, end, read as u32, 1, Kind::MfmCrc, 16, f, out);
                    let id = chrn(v[0], v[1], v[2], v[3]);
                    self.ann(s0, end, id, 2, Kind::MfmId, 0, f, out);
                    self.last_id = Some((id, end, f == 0));
                    self.rec = Rec::Hunt;
                    self.aligned = false;
                }
            }
            Rec::Data {
                start: s0,
                ref mut crc,
                len,
                ref mut got,
                payload_start,
                ref mut crc_start,
                ref mut read,
                tag,
                id,
            } => {
                if *got < len {
                    *crc = crc16(*crc, b);
                    *got += 1;
                    if *got == len {
                        self.ann(payload_start, end, len, 1, Kind::MfmPayload, 0, 0, out);
                    }
                } else if *crc_start == 0 {
                    *crc_start = start;
                    *read = (b as u16) << 8;
                } else {
                    let r = *read | b as u16;
                    let (calc, cs) = (*crc, *crc_start);
                    let f = if r == calc { 0 } else { flag::CHECKSUM };
                    self.ann(cs, end, r as u32, 1, Kind::MfmCrc, 16, f, out);
                    self.ann(s0, end, id, 2, Kind::MfmData, tag, f, out);
                    self.rec = Rec::Hunt;
                    self.aligned = false;
                }
            }
        }
    }

    fn push_bit(&mut self, b: bool, time: f64, out: &mut Vec<Annotation>) {
        self.shift = self.shift << 1 | b as u16;
        self.times[self.ti] = time;
        self.ti = (self.ti + 1) % 16;
        let half = self.period / 2.0;
        // times[ti] is now the oldest of the last 16 bits.
        let span = |s: &Self| {
            let z = ((time + half) as u64).min(s.now);
            ((s.times[s.ti] - half).max(0.0) as u64, z)
        };
        // Only A1 marks are looked for: the C2 pattern also appears, shifted, where 00 bytes run into
        // an A1 mark, so the index address mark (C2 C2 C2 FC) is not decoded.
        if self.shift == A1_SYNC {
            let (a, z) = span(self);
            let a = a.max(self.last_end);
            self.last_end = z;
            self.sync(self.shift, a, z, out);
        } else if self.aligned {
            self.nbits += 1;
            if self.nbits == 16 {
                self.nbits = 0;
                let mut v = 0u8;
                for k in 0..8 {
                    v |= (((self.shift >> (14 - 2 * k)) & 1) as u8) << (7 - k);
                }
                let (a, z) = span(self);
                let a = a.max(self.last_end);
                self.last_end = z;
                self.byte(v, a, z, out);
            }
        }
    }

    fn transition(&mut self, t: u64, out: &mut Vec<Annotation>) {
        self.now = t;
        let tf = t as f64;
        let Some(clock) = self.clock else {
            self.clock = Some(tf);
            return;
        };
        let n = ((tf - clock) / self.period).round();
        if n > 16.0 {
            // A long gap: start over.
            self.abort(t, out);
            self.clock = Some(tf);
            self.period = self.nominal;
            return;
        }
        if !(2.0..=4.0).contains(&n) && !matches!(self.rec, Rec::Hunt) {
            self.abort(t, out);
        }
        if n < 1.0 {
            return; // a glitch next to the last transition
        }
        let ideal = clock + n * self.period;
        let err = tf - ideal;
        let new = ideal + err * 0.5;
        // Follow slow speed changes, within 10 % of the nominal cell.
        self.period = (self.period + 0.02 * err / n).clamp(self.nominal * 0.9, self.nominal * 1.1);
        let k = n as usize;
        for i in 1..=k {
            self.push_bit(i == k, clock + (new - clock) * i as f64 / n, out);
        }
        self.clock = Some(new);
    }
}

impl Decoder for Mfm {
    fn name(&self) -> &'static str {
        "MFM"
    }

    fn lanes(&self) -> &'static [&'static str] {
        &["Bytes", "Fields", "Records", "Index"]
    }

    fn lane_used(&self, lane: usize) -> bool {
        lane < 3 || self.cfg.index.is_some()
    }

    fn mask(&self) -> u32 {
        1 << self.cfg.data | self.cfg.index.map_or(0, |c| 1 << c)
    }

    fn reset(&mut self, sample_rate: f64) {
        *self = Self::new(self.cfg.clone());
        self.rate = sample_rate;
        self.nominal = sample_rate / (2.0 * self.cfg.rate);
        self.period = self.nominal;
    }

    fn change(&mut self, t: u64, state: u32, out: &mut Vec<Annotation>) {
        if !self.primed {
            self.primed = true;
            self.prev = state;
            return;
        }
        let d = self.cfg.data;
        if self.active(state, d) && !self.active(self.prev, d) {
            self.transition(t, out);
        }
        if let Some(ix) = self.cfg.index {
            let (was, now) = (self.active(self.prev, ix), self.active(state, ix));
            if now && !was {
                self.idx_start = Some(t);
            } else if was && !now {
                if let Some(s) = self.idx_start.take() {
                    let rpm = self
                        .idx_prev
                        .map_or(0, |p| (600.0 * self.rate / (s - p) as f64).round() as u32);
                    self.idx_prev = Some(s);
                    self.ann(s, t, rpm, 3, Kind::MfmIndex, 0, 0, out);
                }
            }
        }
        self.prev = state;
    }
}

/// The data bytes of a data record or payload `rec`, from the bytes lane `bytes` (sorted): without
/// the sync marks, the mark byte and the CRC. Empty for other annotations.
pub fn record_data<'a>(bytes: &'a [Annotation], rec: &Annotation) -> &'a [Annotation] {
    let inside = crate::telegram_chars(bytes, rec);
    match rec.kind {
        Kind::MfmPayload => inside,
        Kind::MfmData => {
            // Sync marks, then the mark byte.
            let first = inside
                .iter()
                .position(|b| b.kind != Kind::MfmSync)
                .map_or(inside.len(), |i| i + 1);
            let body = &inside[first.min(inside.len())..];
            // A complete record ends with its two CRC bytes.
            let crc = if rec.flags & flag::INCOMPLETE == 0 {
                2
            } else {
                0
            };
            &body[..body.len().saturating_sub(crc)]
        }
        _ => &[],
    }
}

/// Text of an MFM annotation.
pub fn label(a: &Annotation, fmt: Format) -> String {
    let fmt = if fmt == Format::Ascii {
        Format::Hex
    } else {
        fmt
    };
    let v = |x: u32| format_value(x, 8, fmt);
    let chr = |p: u32| {
        format!(
            "C {} H {} R {}",
            v(p >> 24),
            v(p >> 16 & 0xFF),
            v(p >> 8 & 0xFF)
        )
    };
    match a.kind {
        Kind::MfmSync => format!("{:02X}*", a.value),
        Kind::MfmMark => match a.value {
            0xFE => "ID".into(),
            0xFA | 0xFB => "DAM".into(),
            0xF8 | 0xF9 => "DDAM".into(),
            0xFC => "IAM".into(),
            x => format!("Mark {x:02X}"),
        },
        Kind::MfmTrack => format!("C{}", v(a.value)),
        Kind::MfmHead => format!("H{}", v(a.value)),
        Kind::MfmSector => format!("R{}", v(a.value)),
        Kind::MfmSize => format!("N{}", a.value),
        Kind::MfmPayload => format!("{} bytes", a.value),
        Kind::MfmCrc => format!(
            "{:04X}{}",
            a.value,
            if a.flags & flag::CHECKSUM != 0 {
                " BAD"
            } else {
                ""
            }
        ),
        Kind::MfmId => format!("ID {} N {}", chr(a.value), a.value & 0xFF),
        Kind::MfmData => {
            let what = if a.bits & DELETED != 0 {
                "Deleted data"
            } else {
                "Data"
            };
            if a.bits & HAS_ID != 0 {
                format!("{what} {}", chr(a.value))
            } else {
                what.into()
            }
        }
        Kind::MfmIndex if a.value > 0 => format!("Index {:.1} rpm", a.value as f64 / 10.0),
        _ => "Index".into(),
    }
}

/// The result of [`detect_rate`].
#[derive(Clone, Debug, PartialEq)]
pub struct RateGuess {
    /// The data rate to use: a standard one when within 3 %, else the measured one.
    pub rate: f64,
    /// The measured data rate.
    pub measured: f64,
    /// Share of the intervals that are 2, 3 or 4 bit cells.
    pub fit: f64,
}

fn fit(iv: &[f64], cell: f64) -> (f64, f64) {
    let (mut ok, mut wk, mut kk) = (0usize, 0.0, 0.0);
    for &w in iv {
        let r = w / cell;
        let k = r.round();
        if (2.0..=4.0).contains(&k) && (r - k).abs() < 0.35 {
            ok += 1;
            wk += w * k;
            kk += k * k;
        }
    }
    if ok == 0 {
        (0.0, cell)
    } else {
        (ok as f64 / iv.len() as f64, wk / kk)
    }
}

/// Detect the data rate from the sample numbers of the active edges of the read data line.
pub fn detect_rate(edges: &[u64], sample_rate: f64) -> Result<RateGuess, String> {
    let mut iv: Vec<f64> = edges.windows(2).map(|w| (w[1] - w[0]) as f64).collect();
    if iv.len() < 100 {
        return Err(format!(
            "only {} pulses on this channel: capture a spinning disk first",
            iv.len() + 1
        ));
    }
    let mut sorted = iv.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let med = sorted[sorted.len() / 2];
    // Drop index gaps and the like: valid MFM never has more than 4 cells, the median at least 2.
    iv.retain(|&w| w < med * 2.5);
    let best = [2.0, 3.0, 4.0]
        .iter()
        .map(|k| {
            let (_, c) = fit(&iv, med / k);
            let (_, c) = fit(&iv, c);
            fit(&iv, c)
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap();
    let (score, cell) = best;
    if score < 0.8 || cell < 3.0 {
        return Err(
            "the pulses do not look like MFM (2, 3 and 4 bit cells), or the sample rate is too low"
                .into(),
        );
    }
    let measured = sample_rate / (2.0 * cell);
    let rate = RATES
        .iter()
        .map(|r| r.0)
        .find(|r| (measured / r - 1.0).abs() <= 0.03)
        .unwrap_or(measured);
    Ok(RateGuess {
        rate,
        measured,
        fit: score,
    })
}

/// Which records a [`RecordPat`] applies to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RecordKind {
    /// ID and data records.
    #[default]
    Any,
    /// ID records.
    Id,
    /// Data records with a normal data mark.
    Data,
    /// Data records with a deleted data mark.
    Deleted,
}

/// A pattern for one MFM record (ID or data): its kind, the cylinder, head, sector and size code with
/// don't-care bits, and optionally only records with a CRC error (or cut short). A data record carries
/// the CHRN of the ID record before it; without one it only matches when no field is asked for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RecordPat {
    /// Which records.
    pub kind: RecordKind,
    /// C, H, R, N packed as by [`chrn`].
    pub value: u32,
    /// The bits of `value` that are compared.
    pub care: u32,
    /// Only records with a bad CRC or cut short.
    pub bad: bool,
}

impl RecordPat {
    /// Whether annotation `a` is a record this pattern matches.
    pub fn matches(&self, a: &Annotation) -> bool {
        let kind = match a.kind {
            Kind::MfmId => matches!(self.kind, RecordKind::Any | RecordKind::Id),
            Kind::MfmData => match self.kind {
                RecordKind::Any => true,
                RecordKind::Data => a.bits & DELETED == 0,
                RecordKind::Deleted => a.bits & DELETED != 0,
                RecordKind::Id => false,
            },
            _ => false,
        };
        let known = a.kind == Kind::MfmId || a.bits & HAS_ID != 0 || self.care == 0;
        kind && known && (a.value ^ self.value) & self.care == 0 && (!self.bad || a.is_error())
    }
}

/// The fields of a record pattern, in CHRN order, with their shift in the packed value.
const FIELDS: [(char, u32); 4] = [('C', 24), ('H', 16), ('R', 8), ('N', 0)];

/// Parse a record pattern: `ID`, `DATA` or `DEL` for the kind (none: any record), `C`, `H`, `R`, `N`
/// followed by a hex value for the fields (`C4D`, `R 01`, with `X` for a free nibble: `CX`), and `BAD`
/// for records with a CRC error. A record's label ("ID C 4D H 00 R 01 N 2") is a pattern for it.
pub fn parse_record_pattern(text: &str) -> Result<RecordPat, String> {
    let up = text.to_ascii_uppercase();
    let mut tokens = up
        .split(|c: char| c.is_whitespace() || c == ',')
        .filter(|t| !t.is_empty())
        .peekable();
    let mut p = RecordPat::default();
    let mut kind_set = false;
    let mut any = false;
    while let Some(tok) = tokens.next() {
        any = true;
        let kind = match tok {
            "ID" => Some(RecordKind::Id),
            "DATA" if p.kind == RecordKind::Deleted => continue, // "Deleted data"
            "DATA" => Some(RecordKind::Data),
            "DEL" | "DELETED" => Some(RecordKind::Deleted),
            "BAD" => {
                p.bad = true;
                continue;
            }
            _ => None,
        };
        if let Some(k) = kind {
            if kind_set {
                return Err("give one record kind: ID, DATA or DEL".into());
            }
            (p.kind, kind_set) = (k, true);
            continue;
        }
        let first = tok.chars().next().unwrap_or(' ');
        let Some(&(name, shift)) = FIELDS.iter().find(|f| f.0 == first) else {
            return Err(format!(
                "'{tok}' is not part of a record pattern (ID, DATA, DEL, C.., H.., R.., N.., BAD)"
            ));
        };
        let digits = match &tok[1..] {
            "" => tokens
                .next()
                .ok_or_else(|| format!("{name} needs a hex value, e.g. {name}01"))?,
            d => d,
        };
        if digits.is_empty() || digits.len() > 2 {
            return Err(format!(
                "{name}{digits}: one byte in hex, e.g. {name}01 or {name}X"
            ));
        }
        if (p.care >> shift) & 0xFF != 0 {
            return Err(format!("{name} is given twice"));
        }
        let (mut v, mut c) = (0u32, 0u32);
        for ch in digits.chars() {
            let (dv, dc) = match ch {
                'X' => (0, 0),
                _ => (
                    ch.to_digit(16)
                        .ok_or_else(|| format!("'{digits}' is not a hex value"))?,
                    0xF,
                ),
            };
            (v, c) = (v << 4 | dv, c << 4 | dc);
        }
        if digits.len() == 1 {
            c |= 0xF0; // one digit: the high nibble is 0
        }
        p.value |= v << shift;
        p.care |= c << shift;
    }
    if !any {
        return Err("enter a record, e.g. ID C4D H0 R01, DATA R01 or BAD".into());
    }
    Ok(p)
}

/// A record pattern in the notation of [`parse_record_pattern`].
pub fn format_record_pattern(p: &RecordPat) -> String {
    let mut parts: Vec<String> = Vec::new();
    match p.kind {
        RecordKind::Any => {}
        RecordKind::Id => parts.push("ID".into()),
        RecordKind::Data => parts.push("DATA".into()),
        RecordKind::Deleted => parts.push("DEL".into()),
    }
    for (name, shift) in FIELDS {
        let (v, c) = ((p.value >> shift) & 0xFF, (p.care >> shift) & 0xFF);
        if c == 0 {
            continue;
        }
        let nib = |k: u32| {
            if (c >> k) & 0xF == 0 {
                'X'
            } else {
                char::from_digit((v >> k) & 0xF, 16)
                    .unwrap()
                    .to_ascii_uppercase()
            }
        };
        parts.push(format!("{name}{}{}", nib(4), nib(0)));
    }
    if p.bad {
        parts.push("BAD".into());
    }
    parts.join(" ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::decode_all;
    use crate::synth::{mfm_sector, Wave};
    use bf_core::{CaptureStore, ChannelCount, StoreConfig};

    const RATE: f64 = 25e6; // 25 samples per 1 us cell at 500 kbit/s

    fn run(bits: &[bool], jitter: f64, cell_scale: f64) -> Vec<Annotation> {
        let cell = RATE / 1e6 * cell_scale;
        let mut w = Wave::new(RATE, (bits.len() as f64 * cell) as usize + 200, 1);
        let mut seed = 12345u32;
        w.flux(0, 50.0, cell, bits, 4, true, |_| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f64 / (1u32 << 24) as f64 * 2.0 * jitter - jitter
        });
        let mut s = CaptureStore::new(StoreConfig::new(ChannelCount::new(8).unwrap(), RATE));
        s.push_samples(&w.samples);
        decode_all(Box::new(Mfm::new(MfmConfig::default())), &s)
    }

    fn track() -> (Vec<bool>, Vec<Vec<u8>>) {
        let mut bits = Vec::new();
        let mut data = Vec::new();
        for r in 1..=3u8 {
            let d: Vec<u8> = (0..512u32).map(|i| (i * 7 + r as u32 * 13) as u8).collect();
            bits.extend(mfm_sector(77, 1, r, &d, r == 3));
            data.push(d);
        }
        (bits, data)
    }

    fn check(a: &[Annotation], data: &[Vec<u8>]) {
        let ids: Vec<_> = a.iter().filter(|a| a.kind == Kind::MfmId).collect();
        let recs: Vec<_> = a.iter().filter(|a| a.kind == Kind::MfmData).collect();
        assert_eq!(ids.len(), 3);
        assert_eq!(recs.len(), 3);
        for (i, (id, rec)) in ids.iter().zip(&recs).enumerate() {
            assert_eq!(id.value, chrn(77, 1, i as u8 + 1, 2));
            assert_eq!(id.flags, 0, "{}", label(id, Format::Hex));
            assert_eq!(rec.flags, 0, "{}", label(rec, Format::Hex));
            assert_eq!(rec.value, id.value);
            assert_eq!(rec.bits & DELETED != 0, i == 2);
            let bytes: Vec<u8> = a
                .iter()
                .filter(|b| {
                    b.lane == 0 && b.kind == Kind::Data && b.start >= rec.start && b.end <= rec.end
                })
                .map(|b| b.value as u8)
                .collect();
            assert_eq!(&bytes[1..513], &data[i][..]);
        }
        for l in 0..3 {
            let lane: Vec<_> = a.iter().filter(|x| x.lane == l).collect();
            assert!(
                lane.windows(2).all(|p| p[0].end <= p[1].start),
                "lane {l} overlaps"
            );
        }
    }

    #[test]
    fn clean_track_decodes() {
        let (bits, data) = track();
        check(&run(&bits, 0.0, 1.0), &data);
    }

    #[test]
    fn jitter_and_speed_error_are_tolerated() {
        let (bits, data) = track();
        check(&run(&bits, 6.0, 1.03), &data);
    }

    #[test]
    fn a_damaged_byte_fails_the_crc() {
        let (mut bits, _) = track();
        // Flip one data bit inside the first sector's payload and fix the clock bits next to it,
        // so the MFM stream stays valid and only the CRC can tell.
        let i = 2000;
        let d = !bits[i + 1];
        bits[i + 1] = d;
        bits[i] = !d && !bits[i - 1];
        bits[i + 2] = !bits[i + 3] && !d;
        let a = run(&bits, 0.0, 1.0);
        let recs: Vec<_> = a.iter().filter(|a| a.kind == Kind::MfmData).collect();
        assert!(recs[0].flags & flag::CHECKSUM != 0);
        assert_eq!(recs[1].flags, 0);
    }

    #[test]
    fn rate_is_detected() {
        let (bits, _) = track();
        let cell = 25.0;
        let edges: Vec<u64> = bits
            .iter()
            .enumerate()
            .filter(|b| *b.1)
            .map(|(i, _)| (i as f64 * cell) as u64)
            .collect();
        let g = detect_rate(&edges, RATE).unwrap();
        assert_eq!(g.rate, 500e3);
        assert!(g.fit > 0.99);
    }

    #[test]
    fn record_patterns_parse_match_and_round_trip() {
        let id = Annotation {
            start: 0,
            end: 10,
            value: chrn(0x4D, 0, 1, 2),
            lane: 2,
            kind: Kind::MfmId,
            bits: 0,
            flags: 0,
        };
        let data = Annotation {
            kind: Kind::MfmData,
            bits: HAS_ID,
            ..id
        };
        let del = Annotation {
            bits: HAS_ID | DELETED,
            ..data
        };
        let bad = Annotation {
            flags: flag::CHECKSUM,
            ..data
        };
        let orphan = Annotation {
            bits: 0,
            value: 0,
            ..data
        };
        let m = |t: &str, a: &Annotation| parse_record_pattern(t).unwrap().matches(a);
        assert!(m("ID C4D H0 R01", &id));
        assert!(!m("ID C4D H0 R02", &id));
        assert!(
            m("C 4D R 01", &data) && m("C4D", &id),
            "no kind: any record"
        );
        assert!(m("data r1", &data) && !m("DATA R1", &del) && m("DEL R1", &del));
        assert!(m("Deleted data C 4D H 00 R 01", &del));
        assert!(m("ID C 4D H 00 R 01 N 2", &id), "a label is a pattern");
        assert!(m("C4X", &id) && !m("C5X", &id));
        assert!(m("BAD", &bad) && !m("BAD", &data) && m("DATA", &bad));
        assert!(m("DATA", &orphan) && !m("DATA R01", &orphan));
        for t in ["ID C4D H00 R01", "DATA R0X BAD", "DEL N02", "BAD", "C4X"] {
            assert_eq!(format_record_pattern(&parse_record_pattern(t).unwrap()), t);
        }
        for t in ["", "ID DATA", "C4D C4E", "R123", "Q1", "R", "CZZ"] {
            assert!(parse_record_pattern(t).is_err(), "{t}");
        }
    }

    #[test]
    fn record_data_is_the_sector_contents() {
        let (bits, data) = track();
        let a = run(&bits, 0.0, 1.0);
        let bytes: Vec<Annotation> = a.iter().filter(|x| x.lane == 0).copied().collect();
        let recs: Vec<_> = a.iter().filter(|x| x.kind == Kind::MfmData).collect();
        let pays: Vec<_> = a.iter().filter(|x| x.kind == Kind::MfmPayload).collect();
        for (i, (r, p)) in recs.iter().zip(&pays).enumerate() {
            for x in [r, p] {
                let got: Vec<u8> = record_data(&bytes, x)
                    .iter()
                    .map(|b| b.value as u8)
                    .collect();
                assert_eq!(got, data[i]);
            }
        }
        let id = a.iter().find(|x| x.kind == Kind::MfmId).unwrap();
        assert!(record_data(&bytes, id).is_empty());
    }

    #[test]
    fn crc_matches_the_known_id_value() {
        // A1 A1 A1 FE 00 00 01 02 has the CRC CA6F.
        let c = [0xA1, 0xA1, 0xA1, 0xFE, 0, 0, 1, 2]
            .iter()
            .fold(0xFFFF, |c, &b| crc16(c, b));
        assert_eq!(c, 0xCA6F);
    }
}
