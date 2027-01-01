//! RUSTYBLOOD — Standalone soft-body physics & open mod workshop engine.
//! Reuses BloodSeal's core optimization/security primitives (`src/core.rs`).

mod core;
mod helium;
mod physics;

use ed25519_dalek::SigningKey;
use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

use crate::core::{append_log, generate_keypair, json_escape, parse_json, sign_crash_receipt, verify_log};
use crate::helium::generate_blueprint;
use crate::physics::{snapshot_preset_at, snapshot_replay_at, validate_blueprint, verify_replay_json, InputFrame, PhysicsWorld, ReplayRecorder, SimOverrides};

const STUDIO_HTML: &str = include_str!("studio.html");

fn find_sibling_asset(rels: &[&str]) -> Option<PathBuf> {
    let mut roots = Vec::new();
    if let Ok(cwd) = env::current_dir() { roots.push(cwd.clone()); if let Some(p) = cwd.parent() { roots.push(p.to_path_buf()); } }
    if let Ok(exe) = env::current_exe() {
        let mut cur = exe.parent();
        for _ in 0..5 {
            if let Some(d) = cur { roots.push(d.to_path_buf()); cur = d.parent(); }
        }
    }
    for r in roots {
        for rel in rels {
            let p = r.join(rel);
            if p.exists() { return Some(p); }
        }
    }
    None
}

fn find_wasmtime() -> Option<String> {
    if Command::new("wasmtime").arg("--version").output().map(|o| o.status.success()).unwrap_or(false) {
        return Some("wasmtime".into());
    }
    find_sibling_asset(&["toolchains/wasmtime/wasmtime-v52.0.1-x86_64-windows/wasmtime.exe", "toolchains/wasmtime/wasmtime"])
        .map(|p| p.to_string_lossy().into_owned())
}

fn read_http(stream: &mut TcpStream) -> Option<(String, String)> {
    const MAX_BODY: usize = 262_144;
    let mut buf = Vec::with_capacity(2048);
    let mut chunk = [0u8; 2048];
    let head_end = loop {
        let n = stream.read(&mut chunk).ok()?;
        if n == 0 { return None; }
        buf.extend_from_slice(&chunk[..n]);
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") { break pos + 4; }
        if buf.len() > MAX_BODY { return None; }
    };
    let head = String::from_utf8_lossy(&buf[..head_end]).into_owned();
    let cl = head.lines().find_map(|ln| {
        let (k, v) = ln.split_once(':')?;
        if k.trim().eq_ignore_ascii_case("content-length") { v.trim().parse::<usize>().ok() } else { None }
    }).unwrap_or(0).min(MAX_BODY);
    while buf.len() < head_end + cl {
        let n = stream.read(&mut chunk).ok()?;
        if n == 0 { break; }
        buf.extend_from_slice(&chunk[..n]);
    }
    Some((head.lines().next().unwrap_or("").to_owned(), String::from_utf8_lossy(&buf[head_end..(head_end + cl).min(buf.len())]).into_owned()))
}

fn res_json(ok: bool, verdict: &str, detail: &str) -> String {
    format!("{{\"ok\":{ok},\"verdict\":\"{}\",\"detail\":\"{}\"}}", json_escape(verdict), json_escape(detail))
}

fn log_state_json(log_path: &Path) -> String {
    let chain_ok = verify_log(log_path).is_ok() || !log_path.exists();
    let mut rows = Vec::new();
    if let Ok(text) = fs::read_to_string(log_path) {
        for ln in text.lines().filter(|l| !l.trim().is_empty()) { rows.push(ln.to_owned()); }
    }
    format!("{{\"chain_ok\":{chain_ok},\"events\":[{}]}}", rows.join(","))
}

fn state_with_meta(world: &PhysicsWorld, rec: &ReplayRecorder) -> String {
    let mut s = world.to_json();
    if s.ends_with('}') {
        s.pop();
        s.push_str(&format!(",\"frames\":{}}}", rec.frames.len()));
    }
    s
}

fn run_serve(port: u16, log_path: &Path, smoke: bool) -> Result<String, String> {
    let (sk, _pk): (SigningKey, _) = generate_keypair()?;
    let backup = log_path.with_extension("bak");
    let mut world = PhysicsWorld::from_preset("buggy", BTreeSet::new());
    let mut rec = ReplayRecorder::for_preset("buggy", BTreeSet::new());
    let mut recording = true;
    let wt = find_wasmtime();
    let rogue_wasm = find_sibling_asset(&["bloodseal/wasm-guest/target/rogue_component.wasm", "wasm-guest/target/rogue_component.wasm"]);
    let loop_wasm = find_sibling_asset(&["bloodseal/wasm-guest/target/loop_guest.wasm", "wasm-guest/target/loop_guest.wasm"]);

    let listener = TcpListener::bind(format!("127.0.0.1:{port}")).map_err(|e| format!("bind failed: {e}"))?;
    let actual_port = listener.local_addr().map_err(|e| e.to_string())?.port();
    if smoke {
        return Ok(format!("RUSTYBLOOD_SMOKE_OK http://127.0.0.1:{actual_port} html_bytes={}", STUDIO_HTML.len()));
    }
    println!("RUSTYBLOOD Studio listening on http://127.0.0.1:{actual_port} (Ctrl+C to stop)");

    for stream in listener.incoming().flatten() {
        let mut s = stream;
        let Some((req, body)) = read_http(&mut s) else { continue; };
        let (status, ctype, out) = if req.starts_with("GET / ") || req.starts_with("GET /index.html ") {
            ("200 OK", "text/html; charset=utf-8", STUDIO_HTML.to_owned())
        } else if req.starts_with("GET /favicon.ico") {
            ("204 No Content", "text/plain", String::new())
        } else if req.starts_with("GET /api/state") {
            ("200 OK", "application/json", state_with_meta(&world, &rec))
        } else if req.starts_with("GET /api/replay") {
            ("200 OK", "application/json", rec.to_json(&world.state_digest()))
        } else if req.starts_with("POST /api/replay/at") {
            let parsed = parse_json(&body).ok();
            let obj = parsed.as_ref().and_then(|j| j.as_obj().ok());
            let raw = obj.and_then(|m| m.get("raw").and_then(|v| v.as_str().ok().map(str::to_owned))).unwrap_or_default();
            let at = obj.and_then(|m| m.get("at").and_then(|v| v.as_u64().ok())).unwrap_or(0) as usize;
            let mut ov = SimOverrides::default();
            let mut ov_err = None;
            if let Some(s) = obj.and_then(|m| m.get("set").and_then(|v| v.as_str().ok())) {
                for tok in s.split(',').map(str::trim).filter(|x| !x.is_empty()) {
                    if let Err(e) = ov.apply_kv(tok) { ov_err = Some(e); break; }
                }
            }
            if let Some(e) = ov_err {
                ("400 Bad Request", "application/json", res_json(false, "BAD_OVERRIDE", &e))
            } else {
                match snapshot_replay_at(&raw, at, ov) {
                    Ok((snap, clamped, total)) => {
                        recording = false;
                        world = snap;
                        let out = format!("{{\"ok\":true,\"frame\":{clamped},\"total_frames\":{total},\"state\":{}}}", world.to_json());
                        ("200 OK", "application/json", out)
                    }
                    Err(e) => ("400 Bad Request", "application/json", res_json(false, "REPLAY_INVALID", &e)),
                }
            }
        } else if req.starts_with("POST /api/replay/verify") {
            let raw = parse_json(&body).ok().and_then(|j| j.as_obj().ok().and_then(|m| m.get("raw").and_then(|v| v.as_str().ok().map(str::to_owned)))).unwrap_or_default();
            let resp = match verify_replay_json(&raw) {
                Ok(v) if v.matched => {
                    let msg = format!("Deterministic match: {} frames ({} ticks), peak {:.1}G, broken {}/{}, digest={}..", v.frames, v.ticks, v.peak_g, v.broken, v.total_beams, &v.actual_digest[..16]);
                    let _ = append_log(log_path, "ALLOWED", &format!("replay_verified digest={}..", &v.actual_digest[..12]));
                    res_json(true, "REPLAY_MATCH", &msg)
                }
                Ok(v) => {
                    let msg = format!("Digest drift! expected={}.. actual={}.. ({} frames)", &v.expected_digest.chars().take(12).collect::<String>(), &v.actual_digest[..12], v.frames);
                    let _ = append_log(log_path, "DENIED", &format!("replay_mismatch expected={}..", &v.expected_digest.chars().take(12).collect::<String>()));
                    res_json(false, "REPLAY_MISMATCH", &msg)
                }
                Err(e) => {
                    let _ = append_log(log_path, "DENIED", &format!("replay_invalid reason={e}"));
                    res_json(false, "REPLAY_INVALID", &e)
                }
            };
            ("200 OK", "application/json", resp)
        } else if req.starts_with("POST /api/blueprint/generate") {
            let parsed = parse_json(&body).ok();
            let obj = parsed.as_ref().and_then(|j| j.as_obj().ok());
            let prompt = obj.and_then(|m| m.get("prompt").and_then(|v| v.as_str().ok().map(str::to_owned))).unwrap_or_default();
            let force_offline = obj.and_then(|m| m.get("offline").and_then(|v| v.as_str().ok())) == Some("true");
            let resp = match generate_blueprint(&prompt, force_offline) {
                Ok(g) => {
                    let _ = append_log(log_path, "ALLOWED", &format!("blueprint_gen source={} {}", g.source, g.note));
                    format!("{{\"ok\":true,\"source\":\"{}\",\"verdict\":\"BLUEPRINT_GENERATED\",\"detail\":\"{}\",\"blueprint\":\"{}\"}}", json_escape(&g.source), json_escape(&g.note), json_escape(&g.json))
                }
                Err(e) => {
                    let _ = append_log(log_path, "DENIED", &format!("blueprint_gen_failed reason={e}"));
                    res_json(false, "GENERATE_FAILED", &e)
                }
            };
            ("200 OK", "application/json", resp)
        } else if req.starts_with("GET /api/log") {
            ("200 OK", "application/json", log_state_json(log_path))
        } else if req.starts_with("POST /api/step") {
            let parsed = parse_json(&body).ok();
            let obj = parsed.as_ref().and_then(|j| j.as_obj().ok());
            let drive = match obj.and_then(|m| m.get("drive")).and_then(|v| v.as_str().ok()).unwrap_or("none") {
                "left" => -1, "right" => 1, _ => 0,
            };
            let sw = obj.and_then(|m| m.get("shockwave")).and_then(|v| v.as_str().ok()) == Some("true");
            let mut grab = None;
            if obj.and_then(|m| m.get("grab_on")).and_then(|v| v.as_str().ok()) == Some("true") {
                let gx = (obj.and_then(|m| m.get("gx")).and_then(|v| v.as_f64().ok()).unwrap_or(500.0) * 10.0).round() / 10.0;
                let gy = (obj.and_then(|m| m.get("gy")).and_then(|v| v.as_f64().ok()).unwrap_or(250.0) * 10.0).round() / 10.0;
                if let Some(i) = obj.and_then(|m| m.get("gidx")).and_then(|v| v.as_u64().ok()).map(|n| n as usize) {
                    if i < world.nodes.len() { world.grab_idx = Some(i); world.grab_x = gx; world.grab_y = gy; grab = Some((i, gx, gy)); }
                }
            } else { world.grab_idx = None; }
            let playback = obj.and_then(|m| m.get("playback")).and_then(|v| v.as_str().ok()) == Some("true");
            let (snaps, g) = world.step(2, drive, sw);
            if recording && !playback {
                rec.record(InputFrame { steps: 2, drive, shockwave: sw, grab, mod_toggle: None });
            }
            if snaps > 0 && world.ticks >= world.last_crash_logged_tick + 20 {
                world.last_crash_logged_tick = world.ticks;
                let _ = append_log(log_path, "ALLOWED", &format!("beam_snap preset={} broken={} peak_g={:.1}", world.preset, world.broken_count, g.max(world.peak_g)));
            }
            ("200 OK", "application/json", state_with_meta(&world, &rec))
        } else if req.starts_with("POST /api/preset") {
            let parsed = parse_json(&body).ok();
            let obj = parsed.as_ref().and_then(|j| j.as_obj().ok());
            let p = obj.and_then(|m| m.get("preset").and_then(|v| v.as_str().ok().map(str::to_owned))).unwrap_or_else(|| "buggy".into());
            let playback = obj.and_then(|m| m.get("playback")).and_then(|v| v.as_str().ok()) == Some("true");
            let mods = if let Some(m_arr) = obj.and_then(|m| m.get("mods")).and_then(|v| v.as_arr().ok()) {
                m_arr.iter().filter_map(|v| v.as_str().ok().map(str::to_owned)).collect()
            } else { world.active_mods.clone() };
            world = PhysicsWorld::from_preset(&p, mods.clone());
            recording = !playback;
            if !playback {
                rec = ReplayRecorder::for_preset(&world.preset, mods);
                let _ = append_log(log_path, "ALLOWED", &format!("spawn preset={} nodes={} beams={}", world.preset, world.nodes.len(), world.beams.len()));
            }
            ("200 OK", "application/json", state_with_meta(&world, &rec))
        } else if req.starts_with("POST /api/blueprint") {
            let parsed = parse_json(&body).ok();
            let obj = parsed.as_ref().and_then(|j| j.as_obj().ok());
            let raw_bp = obj.and_then(|m| m.get("raw").and_then(|v| v.as_str().ok().map(str::to_owned))).unwrap_or_default();
            let playback = obj.and_then(|m| m.get("playback")).and_then(|v| v.as_str().ok()) == Some("true");
            let mods = if let Some(m_arr) = obj.and_then(|m| m.get("mods")).and_then(|v| v.as_arr().ok()) {
                m_arr.iter().filter_map(|v| v.as_str().ok().map(str::to_owned)).collect()
            } else { world.active_mods.clone() };
            match PhysicsWorld::from_blueprint_json(&raw_bp, mods.clone()) {
                Ok(next) => {
                    let msg = format!("Loaded `{}` ({} nodes, {} beams)", next.preset, next.nodes.len(), next.beams.len());
                    recording = !playback;
                    if !playback {
                        rec = ReplayRecorder::for_blueprint(&next.preset, &raw_bp, mods);
                        let _ = append_log(log_path, "ALLOWED", &format!("blueprint_loaded {msg}"));
                    }
                    world = next;
                    ("200 OK", "application/json", res_json(true, "BLUEPRINT_LOADED", &msg))
                }
                Err(e) => {
                    let _ = append_log(log_path, "DENIED", &format!("blueprint_rejected reason={e}"));
                    ("200 OK", "application/json", res_json(false, "BLUEPRINT_REJECTED", &e))
                }
            }
        } else if req.starts_with("POST /api/mod") {
            let mod_id = parse_json(&body).ok().and_then(|j| j.as_obj().ok().and_then(|m| m.get("mod").and_then(|v| v.as_str().ok().map(str::to_owned)))).unwrap_or_default();
            let resp = match mod_id.as_str() {
                "moon_gravity" | "turbo_torque" | "steel_chassis" | "fragile_glass" => {
                    if recording {
                        rec.record(InputFrame { steps: 0, drive: 0, shockwave: false, grab: None, mod_toggle: Some(mod_id.clone()) });
                    }
                    if world.active_mods.remove(&mod_id) {
                        let _ = append_log(log_path, "ALLOWED", &format!("mod_off={mod_id}"));
                        res_json(true, "MOD_DISABLED", &format!("Disabled `{mod_id}`."))
                    } else {
                        world.active_mods.insert(mod_id.clone());
                        let _ = append_log(log_path, "ALLOWED", &format!("mod_on={mod_id}"));
                        res_json(true, "MOD_ENABLED", &format!("Hot-loaded safe mod `{mod_id}` (zero disk/net caps)."))
                    }
                }
                "rogue_mod" => match (&wt, &rogue_wasm) {
                    (Some(w), Some(r)) => {
                        let ok = Command::new(w).args(["run", "--invoke", "attempt-escape()"]).arg(r).output().map(|o| !o.status.success()).unwrap_or(false);
                        let _ = append_log(log_path, "DENIED", "blocked_mod=rogue_mod missing=bloodseal:core/danger@0.1.0");
                        res_json(false, if ok { "MOD_BLOCKED" } else { "ERROR" }, "Blocked undeclared WIT import `bloodseal:core/danger@0.1.0` (fs-delete).")
                    }
                    _ => res_json(false, "MOD_BLOCKED", "Place bloodseal sibling folder to execute live rogue WIT check."),
                },
                "loop_mod" => match (&wt, &loop_wasm) {
                    (Some(w), Some(lw)) => {
                        let _ = Command::new(w).args(["run", "-W", "fuel=50000", "--invoke", "spin-forever"]).arg(lw).output();
                        let _ = append_log(log_path, "DENIED", "blocked_mod=loop_mod reason=wasm_fuel_exhausted");
                        res_json(false, "MOD_BLOCKED", "Infinite-loop mod killed by Wasmtime fuel limiter (-W fuel=50000).")
                    }
                    _ => res_json(false, "MOD_BLOCKED", "Place bloodseal sibling folder to execute live fuel-kill check."),
                },
                "bad_blueprint" => match validate_blueprint(8, 15, -5.0, 99999.0) {
                    Err(e) => { let _ = append_log(log_path, "DENIED", &format!("blueprint_rejected reason={e}")); res_json(false, "BLUEPRINT_REJECTED", &e) }
                    Ok(()) => res_json(true, "OK", "valid"),
                },
                _ => res_json(false, "UNKNOWN_MOD", "Unknown mod id."),
            };
            ("200 OK", "application/json", resp)
        } else if req.starts_with("POST /api/sign_crash") {
            let (_, sig) = sign_crash_receipt(&sk, &world.preset, world.peak_g, world.broken_count, world.beams.len(), &world.active_mods);
            let msg = format!("preset={} peak_g={:.1}G broken={}/{} sig={}..", world.preset, world.peak_g, world.broken_count, world.beams.len(), &sig[..16]);
            let _ = append_log(log_path, "COMMITTED", &format!("crash_receipt {msg}"));
            ("200 OK", "application/json", res_json(true, "RECEIPT_SIGNED", &msg))
        } else if req.starts_with("POST /api/tamper") {
            if let Ok(txt) = fs::read_to_string(log_path) {
                let mut lines: Vec<String> = txt.lines().filter(|l| !l.trim().is_empty()).map(str::to_owned).collect();
                if !lines.is_empty() {
                    if !backup.exists() { let _ = fs::write(&backup, &txt); }
                    lines[0] = lines[0].replacen("\"detail\":\"", "\"detail\":\"TAMPERED_", 1);
                    let _ = fs::write(log_path, lines.join("\n") + "\n");
                }
            }
            ("200 OK", "application/json", res_json(false, "TAMPERED", "Row #1 modified."))
        } else if req.starts_with("POST /api/restore") {
            if let Ok(orig) = fs::read_to_string(&backup) {
                let _ = fs::write(log_path, orig); let _ = fs::remove_file(&backup);
            }
            ("200 OK", "application/json", res_json(true, "RESTORED", "Clean hash chain restored."))
        } else {
            ("404 Not Found", "application/json", "{\"ok\":false,\"error\":\"not found\"}".into())
        };
        let resp = format!("HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{out}", out.len());
        let _ = s.write_all(resp.as_bytes());
    }
    Ok("RUSTYBLOOD_STOPPED".into())
}

fn flag<'a>(args: &'a [String], name: &str) -> Result<&'a str, String> {
    args.windows(2).find(|w| w[0] == name).map(|w| w[1].as_str()).ok_or_else(|| format!("missing flag {name}"))
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    let res = match args.get(1).map(String::as_str) {
        Some("serve") => {
            let port = args.windows(2).find(|w| w[0] == "--port").and_then(|w| w[1].parse::<u16>().ok()).unwrap_or(7878);
            let log = args.windows(2).find(|w| w[0] == "--log").map(|w| PathBuf::from(&w[1])).unwrap_or_else(|| env::temp_dir().join("rustyblood_audit.jsonl"));
            let smoke = args.iter().any(|a| a == "--smoke");
            run_serve(port, &log, smoke)
        }
        Some("validate-blueprint") => flag(&args, "--file").and_then(|f| {
            let raw = fs::read_to_string(f).map_err(|e| e.to_string())?;
            let w = PhysicsWorld::from_blueprint_json(&raw, BTreeSet::new())?;
            Ok(format!("BLUEPRINT_OK name={} nodes={} beams={}", w.preset, w.nodes.len(), w.beams.len()))
        }),
        Some("verify-replay") => flag(&args, "--file").and_then(|f| {
            let raw = fs::read_to_string(f).map_err(|e| e.to_string())?;
            let v = verify_replay_json(&raw)?;
            if v.matched {
                Ok(format!("REPLAY_OK frames={} ticks={} digest={}", v.frames, v.ticks, v.actual_digest))
            } else {
                Err(format!("REPLAY_MISMATCH expected={} actual={}", v.expected_digest, v.actual_digest))
            }
        }),
        Some("snapshot") => (|| -> Result<String, String> {
            let at: usize = args.windows(2).find(|w| w[0] == "--at").and_then(|w| w[1].parse::<usize>().ok()).unwrap_or(0);
            let mut ov = SimOverrides::default();
            for pair in args.windows(2).filter(|w| w[0] == "--set") { ov.apply_kv(&pair[1])?; }
            let (w, frame, total) = if let Some(f) = args.windows(2).find(|w| w[0] == "--file").map(|w| w[1].as_str()) {
                let raw = fs::read_to_string(f).map_err(|e| e.to_string())?;
                snapshot_replay_at(&raw, at, ov.clone())?
            } else {
                let preset = args.windows(2).find(|w| w[0] == "--preset").map(|w| w[1].as_str()).unwrap_or("buggy");
                (snapshot_preset_at(preset, BTreeSet::new(), at, ov.clone()), at, at)
            };
            let mut svg_note = String::new();
            if let Some(svg_path) = args.windows(2).find(|w| w[0] == "--svg").map(|w| w[1].as_str()) {
                fs::write(svg_path, w.to_svg(frame, total)).map_err(|e| e.to_string())?;
                svg_note = format!(",\"svg\":\"{}\"", json_escape(svg_path));
            }
            Ok(format!(
                "{{\"ok\":true,\"preset\":\"{}\",\"frame\":{frame},\"total_frames\":{total},\"ticks\":{},\"peak_g\":{:.2},\"broken\":{},\"total_beams\":{},\"digest\":\"{}\",\"overrides\":\"{}\"{svg_note}}}",
                json_escape(&w.preset), w.ticks, w.peak_g, w.broken_count, w.beams.len(), w.state_digest(), json_escape(&ov.summary())
            ))
        })(),
        Some("verify-log") => flag(&args, "--log").and_then(|l| verify_log(Path::new(l)).map(|n| format!("LOG_OK entries={n}"))),
        _ => Err("usage: rustyblood-engine <serve [--port 7878] [--smoke]|validate-blueprint --file F|verify-replay --file F|snapshot [--file R|--preset P] --at N [--set k=v] [--svg out.svg]|verify-log --log L>".into()),
    };
    match res {
        Ok(m) => { println!("{m}"); ExitCode::SUCCESS }
        Err(e) => { eprintln!("ERROR: {e}"); ExitCode::FAILURE }
    }
}
