//! Core primitives reused from BloodSeal (`Omi811/bloodseal`):
//! FIPS 180-4 SHA-256, UTF-8 JSON parser (with signed floats for physics blueprints),
//! Ed25519 signing/verification, and append-only hash-chained `audit.jsonl`.

use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};
use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::Path;

const K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

pub const GENESIS: &str = "0000000000000000000000000000000000000000000000000000000000000000";

fn sha256_bytes(data: &[u8]) -> [u8; 32] {
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
    ];
    let mut msg = data.to_vec();
    let bit_len = (msg.len() as u64) * 8;
    msg.push(0x80);
    while (msg.len() % 64) != 56 { msg.push(0); }
    msg.extend_from_slice(&bit_len.to_be_bytes());
    for chunk in msg.chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 { w[i] = u32::from_be_bytes([chunk[i * 4], chunk[i * 4 + 1], chunk[i * 4 + 2], chunk[i * 4 + 3]]); }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh.wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g; g = f; f = e; e = d.wrapping_add(t1);
            d = c; c = b; b = a; a = t1.wrapping_add(t2);
        }
        h = [
            h[0].wrapping_add(a), h[1].wrapping_add(b), h[2].wrapping_add(c), h[3].wrapping_add(d),
            h[4].wrapping_add(e), h[5].wrapping_add(f), h[6].wrapping_add(g), h[7].wrapping_add(hh),
        ];
    }
    let mut out = [0u8; 32];
    for (i, word) in h.iter().enumerate() { out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes()); }
    out
}

pub fn to_hex(bytes: &[u8]) -> String { bytes.iter().map(|b| format!("{b:02x}")).collect() }
pub fn sha256_hex(data: &[u8]) -> String { to_hex(&sha256_bytes(data)) }

pub fn const_time_eq(a: &str, b: &str) -> bool {
    let (ab, bb) = (a.as_bytes(), b.as_bytes());
    if ab.len() != bb.len() { return false; }
    ab.iter().zip(bb).fold(0u8, |acc, (x, y)| acc | (x ^ y)) == 0
}

pub fn json_escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', "\\n").replace('\r', "\\r").replace('\t', "\\t")
}

// --- UTF-8 JSON parser with signed float support ---
#[derive(Debug, Clone)]
pub enum Json { Null, Str(String), Num(f64), Bool(bool), Arr(Vec<Json>), Obj(BTreeMap<String, Json>) }

impl Json {
    pub fn as_str(&self) -> Result<&str, String> {
        match self { Json::Str(s) => Ok(s), _ => Err("expected string".into()) }
    }
    pub fn as_f64(&self) -> Result<f64, String> {
        match self { Json::Num(n) => Ok(*n), _ => Err("expected number".into()) }
    }
    pub fn as_u64(&self) -> Result<u64, String> {
        match self { Json::Num(n) if n.is_finite() && *n >= 0.0 => Ok(*n as u64), _ => Err("expected non-negative int".into()) }
    }
    pub fn as_bool(&self) -> Result<bool, String> {
        match self { Json::Bool(b) => Ok(*b), _ => Err("expected bool".into()) }
    }
    pub fn as_arr(&self) -> Result<&Vec<Json>, String> {
        match self { Json::Arr(a) => Ok(a), _ => Err("expected array".into()) }
    }
    pub fn as_obj(&self) -> Result<&BTreeMap<String, Json>, String> {
        match self { Json::Obj(m) => Ok(m), _ => Err("expected object".into()) }
    }
}

struct Parser<'a> { s: &'a [u8], i: usize }
impl<'a> Parser<'a> {
    fn ws(&mut self) { while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() { self.i += 1; } }
    fn expect(&mut self, b: u8) -> Result<(), String> {
        self.ws();
        if self.s.get(self.i) == Some(&b) { self.i += 1; Ok(()) } else { Err(format!("expected '{}' at {}", b as char, self.i)) }
    }
    fn parse_str(&mut self) -> Result<String, String> {
        self.expect(b'"')?;
        let mut out = Vec::new();
        while self.i < self.s.len() {
            let b = self.s[self.i]; self.i += 1;
            if b == b'"' { return String::from_utf8(out).map_err(|_| "invalid UTF-8".into()); }
            if b == b'\\' {
                let esc = *self.s.get(self.i).ok_or("unterminated escape")?; self.i += 1;
                match esc {
                    b'"' => out.push(b'"'),
                    b'\\' => out.push(b'\\'),
                    b'/' => out.push(b'/'),
                    b'b' => out.push(0x08),
                    b'f' => out.push(0x0c),
                    b'n' => out.push(b'\n'),
                    b'r' => out.push(b'\r'),
                    b't' => out.push(b'\t'),
                    b'u' => {
                        let hex = self.s.get(self.i..self.i + 4).ok_or("bad \\u escape")?;
                        let code = u32::from_str_radix(std::str::from_utf8(hex).map_err(|_| "bad \\u")?, 16).map_err(|_| "bad \\u hex")?;
                        self.i += 4;
                        let ch = char::from_u32(code).unwrap_or('\u{FFFD}');
                        let mut buf = [0u8; 4];
                        out.extend_from_slice(ch.encode_utf8(&mut buf).as_bytes());
                    }
                    _ => return Err("bad escape".into()),
                }
            } else { out.push(b); }
        }
        Err("unterminated string".into())
    }
    fn parse_num(&mut self) -> Result<f64, String> {
        self.ws();
        let start = self.i;
        if self.s.get(self.i) == Some(&b'-') { self.i += 1; }
        while self.i < self.s.len() && (self.s[self.i].is_ascii_digit() || matches!(self.s[self.i], b'.' | b'e' | b'E' | b'+' | b'-')) {
            self.i += 1;
        }
        std::str::from_utf8(&self.s[start..self.i]).map_err(|e| e.to_string())?.parse::<f64>().map_err(|e| format!("bad number: {e}"))
    }
    fn parse_val(&mut self) -> Result<Json, String> {
        self.ws();
        match self.s.get(self.i).copied() {
            Some(b'"') => Ok(Json::Str(self.parse_str()?)),
            Some(b'-' | b'0'..=b'9') => Ok(Json::Num(self.parse_num()?)),
            Some(b't') if self.s[self.i..].starts_with(b"true") => { self.i += 4; Ok(Json::Bool(true)) }
            Some(b'f') if self.s[self.i..].starts_with(b"false") => { self.i += 5; Ok(Json::Bool(false)) }
            Some(b'n') if self.s[self.i..].starts_with(b"null") => { self.i += 4; Ok(Json::Null) }
            Some(b'[') => {
                self.i += 1; self.ws();
                let mut xs = Vec::new();
                if self.s.get(self.i) == Some(&b']') { self.i += 1; return Ok(Json::Arr(xs)); }
                loop {
                    xs.push(self.parse_val()?); self.ws();
                    match self.s.get(self.i).copied() {
                        Some(b',') => self.i += 1,
                        Some(b']') => { self.i += 1; break; }
                        _ => return Err("expected ',' or ']'".into()),
                    }
                }
                Ok(Json::Arr(xs))
            }
            Some(b'{') => {
                self.i += 1; self.ws();
                let mut m = BTreeMap::new();
                if self.s.get(self.i) == Some(&b'}') { self.i += 1; return Ok(Json::Obj(m)); }
                loop {
                    let k = self.parse_str()?; self.expect(b':')?;
                    let v = self.parse_val()?; m.insert(k, v); self.ws();
                    match self.s.get(self.i).copied() {
                        Some(b',') => self.i += 1,
                        Some(b'}') => { self.i += 1; break; }
                        _ => return Err("expected ',' or '}'".into()),
                    }
                }
                Ok(Json::Obj(m))
            }
            _ => Err(format!("unexpected token at {}", self.i)),
        }
    }
}

pub fn parse_json(text: &str) -> Result<Json, String> {
    let mut p = Parser { s: text.as_bytes(), i: 0 };
    let v = p.parse_val()?; p.ws();
    if p.i != p.s.len() { return Err("trailing characters".into()); }
    Ok(v)
}

// --- Ed25519 receipt signing ---
pub fn generate_keypair() -> Result<(SigningKey, VerifyingKey), String> {
    let mut seed = [0u8; 32];
    getrandom::getrandom(&mut seed).map_err(|e| format!("CSPRNG error: {e}"))?;
    let sk = SigningKey::from_bytes(&seed);
    let pk = sk.verifying_key();
    Ok((sk, pk))
}

pub fn sign_crash_receipt(sk: &SigningKey, preset: &str, peak_g: f64, broken: usize, total_beams: usize, mods: &BTreeSet<String>) -> (String, String) {
    let mods_csv = mods.iter().cloned().collect::<Vec<_>>().join(",");
    let payload = format!("rustyblood-v1|{preset}|{peak_g:.1}|{broken}|{total_beams}|{mods_csv}");
    let sig: Signature = sk.sign(payload.as_bytes());
    let sig_hex = to_hex(&sig.to_bytes());
    let verified = sk.verifying_key().verify(payload.as_bytes(), &sig).is_ok();
    debug_assert!(verified);
    (payload, sig_hex)
}

// --- Append-only hash-chained event log ---
pub fn append_log(log_path: &Path, event: &str, detail: &str) -> Result<String, String> {
    let (seq, prev) = if log_path.exists() {
        let content = fs::read_to_string(log_path).map_err(|e| e.to_string())?;
        if let Some(last) = content.lines().filter(|l| !l.trim().is_empty()).last() {
            let m = parse_json(last)?.as_obj()?.clone();
            (m.get("seq").ok_or("missing seq")?.as_u64()? + 1, m.get("hash").ok_or("missing hash")?.as_str()?.to_owned())
        } else { (1, GENESIS.to_owned()) }
    } else { (1, GENESIS.to_owned()) };
    let hash = sha256_hex(format!("{prev}|{seq}|{event}|{detail}").as_bytes());
    let line = format!(
        "{{\"seq\":{seq},\"event\":\"{}\",\"detail\":\"{}\",\"prev_hash\":\"{prev}\",\"hash\":\"{hash}\"}}\n",
        json_escape(event), json_escape(detail)
    );
    let mut f = OpenOptions::new().create(true).append(true).open(log_path).map_err(|e| e.to_string())?;
    f.write_all(line.as_bytes()).map_err(|e| e.to_string())?;
    Ok(hash)
}

pub fn verify_log(log_path: &Path) -> Result<u64, String> {
    let content = fs::read_to_string(log_path).map_err(|e| e.to_string())?;
    let mut expected_prev = GENESIS.to_owned();
    let mut expected_seq = 1u64;
    for line in content.lines().filter(|l| !l.trim().is_empty()) {
        let m = parse_json(line)?.as_obj()?.clone();
        let seq = m.get("seq").ok_or("missing seq")?.as_u64()?;
        let ev = m.get("event").ok_or("missing event")?.as_str()?;
        let det = m.get("detail").ok_or("missing detail")?.as_str()?;
        let prev = m.get("prev_hash").ok_or("missing prev_hash")?.as_str()?;
        let hash = m.get("hash").ok_or("missing hash")?.as_str()?;
        if seq != expected_seq || prev != expected_prev { return Err(format!("chain break at seq {seq}")); }
        let recomputed = sha256_hex(format!("{prev}|{seq}|{ev}|{det}").as_bytes());
        if !const_time_eq(hash, &recomputed) { return Err(format!("hash mismatch at seq {seq}")); }
        expected_prev = hash.to_owned();
        expected_seq += 1;
    }
    Ok(expected_seq - 1)
}
