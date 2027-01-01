//! Real 2D soft-body node-beam physics kernel (BeamNG-style springs, dampers,
//! plastic crumpling, stress snapping, crash barrier, node grabber, and mod rules).
//! Zero external crates; all simulation ticks run authoritatively in Rust.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use crate::core::{json_escape, parse_json, sha256_hex};

pub(crate) const WORLD_W: f64 = 1000.0;
pub(crate) const GROUND_Y: f64 = 456.0;
const WALL_L: f64 = 24.0;
const WALL_R: f64 = 976.0;
const DT: f64 = 1.0 / 60.0;
const SUBSTEPS: usize = 8;
const MAX_NODES: usize = 120;
const MAX_BEAMS: usize = 320;

#[derive(Clone, Debug)]
pub(crate) struct Node {
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) vx: f64,
    pub(crate) vy: f64,
    pub(crate) mass: f64,
    pub(crate) pinned: bool,
    pub(crate) wheel: bool,
    pub(crate) radius: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Beam {
    pub(crate) a: usize,
    pub(crate) b: usize,
    pub(crate) rest: f64,
    pub(crate) stiffness: f64,
    pub(crate) damping: f64,
    pub(crate) yield_strain: f64,
    pub(crate) max_strain: f64,
    pub(crate) strain: f64,
    pub(crate) broken: bool,
}

#[derive(Clone, Debug)]
pub(crate) struct Barrier {
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) w: f64,
    pub(crate) h: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Spark {
    pub(crate) x: f64,
    pub(crate) y: f64,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct SimOverrides {
    pub(crate) gravity: Option<f64>,
    pub(crate) torque_mult: Option<f64>,
    pub(crate) strain_mult: Option<f64>,
    pub(crate) shockwave_at: Option<usize>,
    pub(crate) drive_override: Option<i32>,
}

impl SimOverrides {
    pub(crate) fn apply_kv(&mut self, kv: &str) -> Result<(), String> {
        let (k, v) = kv.split_once('=').ok_or_else(|| format!("bad --set `{kv}` (expected key=value)"))?;
        match k.trim() {
            "gravity" => {
                let g: f64 = v.trim().parse().map_err(|e| format!("bad gravity: {e}"))?;
                if !g.is_finite() || !(10.0..=2000.0).contains(&g) { return Err(format!("gravity {g} out of range (10..=2000)")); }
                self.gravity = Some(g);
            }
            "torque" => {
                let t: f64 = v.trim().parse().map_err(|e| format!("bad torque: {e}"))?;
                if !t.is_finite() || !(0.1..=10.0).contains(&t) { return Err(format!("torque {t} out of range (0.1..=10.0)")); }
                self.torque_mult = Some(t);
            }
            "strain_mult" => {
                let s: f64 = v.trim().parse().map_err(|e| format!("bad strain_mult: {e}"))?;
                if !s.is_finite() || !(0.1..=5.0).contains(&s) { return Err(format!("strain_mult {s} out of range (0.1..=5.0)")); }
                self.strain_mult = Some(s);
            }
            "shockwave_at" => {
                let f: usize = v.trim().parse().map_err(|e| format!("bad shockwave_at: {e}"))?;
                self.shockwave_at = Some(f.min(MAX_REPLAY_FRAMES));
            }
            "drive" => {
                let d: i32 = v.trim().parse().map_err(|e| format!("bad drive: {e}"))?;
                if !(-1..=1).contains(&d) { return Err(format!("drive {d} out of range (-1..=1)")); }
                self.drive_override = Some(d);
            }
            other => return Err(format!("unknown --set key `{other}` (use gravity|torque|strain_mult|shockwave_at|drive)")),
        }
        Ok(())
    }

    pub(crate) fn summary(&self) -> String {
        let mut parts = Vec::new();
        if let Some(g) = self.gravity { parts.push(format!("gravity={g:.1}")); }
        if let Some(t) = self.torque_mult { parts.push(format!("torque={t:.2}")); }
        if let Some(s) = self.strain_mult { parts.push(format!("strain_mult={s:.2}")); }
        if let Some(f) = self.shockwave_at { parts.push(format!("shockwave_at={f}")); }
        if let Some(d) = self.drive_override { parts.push(format!("drive={d}")); }
        if parts.is_empty() { "none".into() } else { parts.join(",") }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct PhysicsWorld {
    pub(crate) preset: String,
    pub(crate) nodes: Vec<Node>,
    pub(crate) beams: Vec<Beam>,
    pub(crate) barriers: Vec<Barrier>,
    pub(crate) active_mods: BTreeSet<String>,
    pub(crate) overrides: SimOverrides,
    pub(crate) ticks: u64,
    pub(crate) peak_g: f64,
    pub(crate) max_strain_seen: f64,
    pub(crate) broken_count: usize,
    pub(crate) recent_snaps: Vec<Spark>,
    pub(crate) grab_idx: Option<usize>,
    pub(crate) grab_x: f64,
    pub(crate) grab_y: f64,
    pub(crate) last_crash_logged_tick: u64,
}

fn node(x: f64, y: f64, mass: f64, pinned: bool, wheel: bool, radius: f64) -> Node {
    Node { x, y, vx: 0.0, vy: 0.0, mass, pinned, wheel, radius }
}

fn add_beam(nodes: &[Node], beams: &mut Vec<Beam>, a: usize, b: usize, k: f64, d: f64, yield_s: f64, max_s: f64) {
    let dx = nodes[b].x - nodes[a].x;
    let dy = nodes[b].y - nodes[a].y;
    let rest = (dx * dx + dy * dy).sqrt().max(1.0);
    beams.push(Beam { a, b, rest, stiffness: k, damping: d, yield_strain: yield_s, max_strain: max_s, strain: 0.0, broken: false });
}

/// BloodSeal invariant validator: rejects NaN, negative mass, runaway stiffness, or oversized graphs.
pub(crate) fn validate_blueprint(node_count: usize, beam_count: usize, min_mass: f64, max_stiffness: f64) -> Result<(), String> {
    if node_count == 0 || node_count > MAX_NODES {
        return Err(format!("node_count {node_count} out of bounds (1..={MAX_NODES})"));
    }
    if beam_count > MAX_BEAMS {
        return Err(format!("beam_count {beam_count} exceeds limit {MAX_BEAMS}"));
    }
    if !min_mass.is_finite() || min_mass <= 0.0 {
        return Err(format!("invalid node mass {min_mass} (must be finite and > 0)"));
    }
    if !max_stiffness.is_finite() || max_stiffness <= 0.0 || max_stiffness > 2500.0 {
        return Err(format!("invalid stiffness {max_stiffness} (must be 0 < k <= 2500)"));
    }
    Ok(())
}

impl PhysicsWorld {
    /// Step 2: Load & strictly validate a custom JSON Workshop blueprint (no NaN, mass <= 0, bloat, or bad indices).
    pub(crate) fn from_blueprint_json(raw: &str, mods: BTreeSet<String>) -> Result<Self, String> {
        let root = parse_json(raw)?;
        let obj = root.as_obj()?;
        let name = obj.get("name").and_then(|v| v.as_str().ok()).unwrap_or("custom-blueprint");
        let n_arr = obj.get("nodes").ok_or("blueprint missing `nodes` array")?.as_arr()?;
        let b_arr = obj.get("beams").ok_or("blueprint missing `beams` array")?.as_arr()?;
        if n_arr.is_empty() || n_arr.len() > MAX_NODES {
            return Err(format!("node_count {} out of bounds (1..={MAX_NODES})", n_arr.len()));
        }
        if b_arr.len() > MAX_BEAMS {
            return Err(format!("beam_count {} exceeds limit {MAX_BEAMS}", b_arr.len()));
        }
        let mut nodes = Vec::with_capacity(n_arr.len());
        let mut min_mass = f64::INFINITY;
        for nv in n_arr {
            let m = nv.as_obj()?;
            let x = m.get("x").ok_or("node missing x")?.as_f64()?;
            let y = m.get("y").ok_or("node missing y")?.as_f64()?;
            let mass = m.get("mass").ok_or("node missing mass")?.as_f64()?;
            if !x.is_finite() || !y.is_finite() { return Err("node coordinates must be finite".into()); }
            if !mass.is_finite() || mass <= 0.0 || mass > 500.0 { return Err(format!("invalid node mass {mass} (0 < mass <= 500)")); }
            if mass < min_mass { min_mass = mass; }
            let pinned = m.get("pinned").and_then(|v| v.as_bool().ok()).unwrap_or(false);
            let wheel = m.get("wheel").and_then(|v| v.as_bool().ok()).unwrap_or(false);
            let radius = m.get("radius").and_then(|v| v.as_f64().ok()).unwrap_or(if wheel { 22.0 } else { 7.0 }).clamp(4.0, 48.0);
            nodes.push(node(x.clamp(WALL_L + radius, WALL_R - radius), y.clamp(20.0, GROUND_Y - radius), mass, pinned, wheel, radius));
        }
        let mut beams = Vec::with_capacity(b_arr.len());
        let mut max_k = 0.0f64;
        for bv in b_arr {
            let m = bv.as_obj()?;
            let a = m.get("a").ok_or("beam missing a")?.as_u64()? as usize;
            let b = m.get("b").ok_or("beam missing b")?.as_u64()? as usize;
            if a >= nodes.len() || b >= nodes.len() || a == b {
                return Err(format!("invalid beam indices ({a}, {b}) for {} nodes", nodes.len()));
            }
            let k = m.get("k").and_then(|v| v.as_f64().ok()).unwrap_or(760.0);
            let d = m.get("d").and_then(|v| v.as_f64().ok()).unwrap_or(22.0).clamp(0.0, 200.0);
            let max_s = m.get("max_strain").and_then(|v| v.as_f64().ok()).unwrap_or(0.32).clamp(0.08, 1.5);
            if k > max_k { max_k = k; }
            validate_blueprint(nodes.len(), b_arr.len(), min_mass, max_k)?;
            add_beam(&nodes, &mut beams, a, b, k, d, max_s * 0.42, max_s);
        }
        if beams.is_empty() { validate_blueprint(nodes.len(), 0, min_mass, 1.0)?; }
        let barriers = vec![Barrier { x: 800.0, y: 310.0, w: 66.0, h: 146.0 }];
        Ok(Self {
            preset: name.into(), nodes, beams, barriers, active_mods: mods, overrides: SimOverrides::default(),
            ticks: 0, peak_g: 0.0, max_strain_seen: 0.0, broken_count: 0,
            recent_snaps: Vec::new(), grab_idx: None, grab_x: 0.0, grab_y: 0.0, last_crash_logged_tick: 0,
        })
    }

    pub(crate) fn from_preset(preset: &str, mods: BTreeSet<String>) -> Self {
        let mut nodes = Vec::new();
        let mut beams = Vec::new();
        let mut barriers = Vec::new();
        let name = match preset {
            "bridge" => {
                let cols = 7;
                let span = 760.0;
                let x0 = 120.0;
                let step = span / (cols - 1) as f64;
                for i in 0..cols {
                    let pin = i == 0 || i == cols - 1;
                    nodes.push(node(x0 + i as f64 * step, 290.0, 2.2, pin, false, 7.0));
                }
                for i in 0..cols {
                    let pin = i == 0 || i == cols - 1;
                    nodes.push(node(x0 + i as f64 * step, 210.0, 1.5, pin, false, 6.0));
                }
                for i in 0..(cols - 1) {
                    add_beam(&nodes, &mut beams, i, i + 1, 900.0, 24.0, 0.14, 0.28);
                    add_beam(&nodes, &mut beams, cols + i, cols + i + 1, 760.0, 22.0, 0.13, 0.26);
                    add_beam(&nodes, &mut beams, i, cols + i + 1, 680.0, 20.0, 0.12, 0.24);
                    add_beam(&nodes, &mut beams, i + 1, cols + i, 680.0, 20.0, 0.12, 0.24);
                }
                for i in 0..cols {
                    add_beam(&nodes, &mut beams, i, cols + i, 820.0, 22.0, 0.14, 0.28);
                }
                // Heavy test mass resting on the center deck node so the span visibly sags
                let mid_top = cols + cols / 2;
                nodes[mid_top].mass = 18.0;
                nodes[mid_top].radius = 12.0;
                "bridge"
            }
            "tower" => {
                let floors = 4;
                let x_l = 420.0;
                let x_r = 560.0;
                let floor_h = 74.0;
                for f in 0..=floors {
                    let y = GROUND_Y - 10.0 - f as f64 * floor_h;
                    let pin = f == 0;
                    nodes.push(node(x_l, y, 2.0, pin, false, 7.0));
                    nodes.push(node(x_r, y, 2.0, pin, false, 7.0));
                }
                for f in 0..floors {
                    let b0 = f * 2;
                    let b1 = b0 + 1;
                    let t0 = b0 + 2;
                    let t1 = b0 + 3;
                    add_beam(&nodes, &mut beams, b0, t0, 820.0, 24.0, 0.12, 0.26);
                    add_beam(&nodes, &mut beams, b1, t1, 820.0, 24.0, 0.12, 0.26);
                    add_beam(&nodes, &mut beams, t0, t1, 780.0, 22.0, 0.12, 0.26);
                    add_beam(&nodes, &mut beams, b0, t1, 600.0, 18.0, 0.10, 0.22);
                    add_beam(&nodes, &mut beams, b1, t0, 600.0, 18.0, 0.10, 0.22);
                }
                "tower"
            }
            "wall" => {
                let cols = 5;
                let rows = 4;
                let x0 = 360.0;
                let cell = 64.0;
                for r in 0..rows {
                    for c in 0..cols {
                        let y = GROUND_Y - 10.0 - r as f64 * cell;
                        let pin = r == 0;
                        nodes.push(node(x0 + c as f64 * cell, y, 1.8, pin, false, 7.0));
                    }
                }
                for r in 0..rows {
                    for c in 0..cols {
                        let idx = r * cols + c;
                        if c + 1 < cols { add_beam(&nodes, &mut beams, idx, idx + 1, 740.0, 22.0, 0.10, 0.20); }
                        if r + 1 < rows { add_beam(&nodes, &mut beams, idx, idx + cols, 740.0, 22.0, 0.10, 0.20); }
                        if c + 1 < cols && r + 1 < rows {
                            add_beam(&nodes, &mut beams, idx, idx + cols + 1, 520.0, 16.0, 0.08, 0.17);
                            add_beam(&nodes, &mut beams, idx + 1, idx + cols, 520.0, 16.0, 0.08, 0.17);
                        }
                    }
                }
                "wall"
            }
            _ => {
                // Soft-Body Buggy with deformable nose crumple zone, roof cage & 2 driven wheels
                nodes.push(node(185.0, 424.0, 3.6, false, true, 22.0)); // 0: rear wheel
                nodes.push(node(315.0, 424.0, 3.6, false, true, 22.0)); // 1: front wheel
                nodes.push(node(165.0, 372.0, 2.2, false, false, 7.0)); // 2: rear chassis
                nodes.push(node(250.0, 372.0, 2.4, false, false, 7.0)); // 3: mid chassis
                nodes.push(node(335.0, 372.0, 2.0, false, false, 7.0)); // 4: front chassis
                nodes.push(node(372.0, 382.0, 1.4, false, false, 7.0)); // 5: crumple bumper
                nodes.push(node(195.0, 316.0, 1.5, false, false, 7.0)); // 6: rear roof
                nodes.push(node(288.0, 316.0, 1.5, false, false, 7.0)); // 7: front roof

                let pairs: &[(usize, usize, f64, f64, f64)] = &[
                    // Suspension (springy, resilient)
                    (0, 2, 760.0, 26.0, 0.45), (0, 3, 760.0, 26.0, 0.45),
                    (1, 3, 760.0, 26.0, 0.45), (1, 4, 760.0, 26.0, 0.45),
                    (0, 1, 560.0, 24.0, 0.45),
                    // Floor frame
                    (2, 3, 980.0, 30.0, 0.36), (3, 4, 980.0, 30.0, 0.36),
                    // Roof & roll cage (yields & snaps on hard crash!)
                    (2, 6, 780.0, 24.0, 0.25), (3, 6, 620.0, 20.0, 0.24),
                    (3, 7, 620.0, 20.0, 0.24), (4, 7, 660.0, 20.0, 0.22),
                    (6, 7, 780.0, 22.0, 0.24),
                    // Crumple nose bumper
                    (4, 5, 580.0, 20.0, 0.22), (1, 5, 500.0, 18.0, 0.20), (7, 5, 420.0, 16.0, 0.19),
                ];
                for &(a, b, k, d, max_s) in pairs {
                    add_beam(&nodes, &mut beams, a, b, k, d, max_s * 0.42, max_s);
                }
                barriers.push(Barrier { x: 800.0, y: 310.0, w: 66.0, h: 146.0 });
                "buggy"
            }
        };
        Self {
            preset: name.into(),
            nodes,
            beams,
            barriers,
            active_mods: mods,
            overrides: SimOverrides::default(),
            ticks: 0,
            peak_g: 0.0,
            max_strain_seen: 0.0,
            broken_count: 0,
            recent_snaps: Vec::new(),
            grab_idx: None,
            grab_x: 0.0,
            grab_y: 0.0,
            last_crash_logged_tick: 0,
        }
    }

    pub(crate) fn step(&mut self, steps: usize, drive: i32, shockwave: bool) -> (usize, f64) {
        let gravity = self.overrides.gravity.unwrap_or(if self.active_mods.contains("moon_gravity") { 170.0 } else { 580.0 });
        let torque_mult = self.overrides.torque_mult.unwrap_or(if self.active_mods.contains("turbo_torque") { 2.4 } else { 1.0 });
        let strain_mult = self.overrides.strain_mult.unwrap_or(if self.active_mods.contains("steel_chassis") {
            1.95
        } else if self.active_mods.contains("fragile_glass") {
            0.42
        } else {
            1.0
        });

        let mut snaps_this_call = 0usize;
        let mut peak_step_g = 0.0f64;
        self.recent_snaps.clear();

        if shockwave {
            let cx = self.nodes.iter().map(|n| n.x).sum::<f64>() / self.nodes.len().max(1) as f64;
            let cy = self.nodes.iter().map(|n| n.y).sum::<f64>() / self.nodes.len().max(1) as f64;
            if self.preset == "buggy" {
                for n in &mut self.nodes {
                    if !n.pinned { n.vy -= 280.0; n.vx += 310.0 * torque_mult; }
                }
            } else if self.preset == "bridge" {
                for n in &mut self.nodes {
                    if n.pinned { continue; }
                    let dist_c = (n.x - 500.0).abs();
                    let factor = (1.0 - dist_c / 420.0).max(0.0);
                    n.vy += 680.0 * factor;
                }
            } else {
                for n in &mut self.nodes {
                    if n.pinned { continue; }
                    let dx = (n.x - cx) + 0.5;
                    let dy = n.y - cy - 18.0;
                    let dist = (dx * dx + dy * dy).sqrt().max(16.0);
                    let push = 780.0 / (dist * 0.02 + 1.0);
                    n.vx += (dx / dist) * push + 280.0;
                    n.vy += (dy / dist) * push - 140.0;
                }
            }
        }

        let sub_dt = DT / SUBSTEPS as f64;
        let count = steps.clamp(1, 4);
        for _ in 0..count {
            for _ in 0..SUBSTEPS {
                let mut fx = vec![0.0f64; self.nodes.len()];
                let mut fy = vec![gravity; self.nodes.len()];
                for (i, n) in self.nodes.iter().enumerate() {
                    fy[i] *= n.mass;
                    if drive != 0 {
                        if n.wheel {
                            fx[i] += drive as f64 * 1250.0 * torque_mult;
                        } else if self.preset == "buggy" && !n.pinned {
                            fx[i] += drive as f64 * 260.0 * torque_mult;
                        }
                    }
                }

                // BeamNG-style node grabber spring
                if let Some(gi) = self.grab_idx {
                    if let Some(n) = self.nodes.get(gi) {
                        if !n.pinned {
                            fx[gi] += (self.grab_x - n.x) * 320.0 - n.vx * 18.0;
                            fy[gi] += (self.grab_y - n.y) * 320.0 - n.vy * 18.0;
                        }
                    }
                }

                for b in &mut self.beams {
                    if b.broken { continue; }
                    let na = &self.nodes[b.a];
                    let nb = &self.nodes[b.b];
                    let dx = nb.x - na.x;
                    let dy = nb.y - na.y;
                    let dist = (dx * dx + dy * dy).sqrt().max(0.001);
                    let nx = dx / dist;
                    let ny = dy / dist;
                    let ext = dist - b.rest;
                    let strain = (ext / b.rest.max(1.0)).abs();
                    b.strain = strain;
                    if strain > self.max_strain_seen { self.max_strain_seen = strain; }

                    let max_s = b.max_strain * strain_mult;
                    let yield_s = b.yield_strain * strain_mult;
                    if strain > max_s {
                        b.broken = true;
                        self.broken_count += 1;
                        snaps_this_call += 1;
                        self.recent_snaps.push(Spark { x: (na.x + nb.x) * 0.5, y: (na.y + nb.y) * 0.5 });
                        continue;
                    }
                    // Permanent plastic deformation beyond yield limit
                    if strain > yield_s {
                        b.rest += ext * 0.005;
                    }

                    let rvx = nb.vx - na.vx;
                    let rvy = nb.vy - na.vy;
                    let vel_n = rvx * nx + rvy * ny;
                    let f = b.stiffness * ext + b.damping * vel_n;
                    fx[b.a] += f * nx; fy[b.a] += f * ny;
                    fx[b.b] -= f * nx; fy[b.b] -= f * ny;
                }

                for (i, n) in self.nodes.iter_mut().enumerate() {
                    if n.pinned { continue; }
                    let ax = fx[i] / n.mass;
                    let ay = fy[i] / n.mass;
                    let g = (ax * ax + ay * ay).sqrt() / 580.0;
                    if g > peak_step_g { peak_step_g = g; }

                    n.vx = ((n.vx + ax * sub_dt) * 0.9992).clamp(-1400.0, 1400.0);
                    n.vy = ((n.vy + ay * sub_dt) * 0.9992).clamp(-1400.0, 1400.0);
                    n.x += n.vx * sub_dt;
                    n.y += n.vy * sub_dt;

                    // Ground contact + rolling resistance / friction
                    let floor = GROUND_Y - n.radius;
                    if n.y > floor {
                        let impact_vy = n.vy.abs();
                        if impact_vy > 180.0 {
                            let ig = impact_vy / 85.0;
                            if ig > peak_step_g { peak_step_g = ig; }
                        }
                        n.y = floor;
                        n.vy = if n.vy > 70.0 { -n.vy * 0.28 } else { 0.0 };
                        n.vx *= if n.wheel { 0.994 } else { 0.94 };
                    }
                    // Arena walls
                    if n.x < WALL_L + n.radius {
                        n.x = WALL_L + n.radius;
                        n.vx = n.vx.abs() * 0.45;
                    }
                    if n.x > WALL_R - n.radius {
                        n.x = WALL_R - n.radius;
                        n.vx = -n.vx.abs() * 0.45;
                    }
                    if n.y < 16.0 + n.radius {
                        n.y = 16.0 + n.radius;
                        n.vy = n.vy.abs() * 0.3;
                    }
                    // Solid crash barriers (for real buggy crumple tests!)
                    for bar in &self.barriers {
                        let cx = n.x.clamp(bar.x, bar.x + bar.w);
                        let cy = n.y.clamp(bar.y, bar.y + bar.h);
                        let dx = n.x - cx;
                        let dy = n.y - cy;
                        let d2 = dx * dx + dy * dy;
                        if d2 < n.radius * n.radius {
                            let d = d2.sqrt().max(0.001);
                            let nx = dx / d;
                            let ny = dy / d;
                            let pen = n.radius - d;
                            n.x += nx * pen;
                            n.y += ny * pen;
                            let vn = n.vx * nx + n.vy * ny;
                            if vn < 0.0 {
                                let ig = (-vn) / 65.0;
                                if ig > peak_step_g { peak_step_g = ig; }
                                n.vx -= 1.38 * vn * nx;
                                n.vy -= 1.38 * vn * ny;
                                n.vx *= 0.85;
                            }
                        }
                    }
                    // Safety invariant: never let NaN enter authoritative state
                    if !n.x.is_finite() || !n.y.is_finite() || !n.vx.is_finite() || !n.vy.is_finite() {
                        n.x = WORLD_W * 0.5; n.y = 200.0; n.vx = 0.0; n.vy = 0.0;
                    }
                }
            }
            self.ticks += 1;
        }
        if peak_step_g > self.peak_g { self.peak_g = peak_step_g; }
        let _ = PI;
        (snaps_this_call, peak_step_g)
    }

    pub(crate) fn state_digest(&self) -> String {
        let mut bytes = Vec::with_capacity(self.nodes.len() * 32 + self.beams.len() * 9 + 16);
        bytes.extend_from_slice(&self.ticks.to_le_bytes());
        bytes.extend_from_slice(&(self.broken_count as u64).to_le_bytes());
        for n in &self.nodes {
            for v in [n.x, n.y, n.vx, n.vy] { bytes.extend_from_slice(&v.to_bits().to_le_bytes()); }
        }
        for b in &self.beams {
            bytes.extend_from_slice(&b.rest.to_bits().to_le_bytes());
            bytes.push(u8::from(b.broken));
        }
        sha256_hex(&bytes)
    }

    pub(crate) fn to_svg(&self, frame: usize, total_frames: usize) -> String {
        let digest = self.state_digest();
        let mut s = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 1000 480\" width=\"1000\" height=\"480\">\n\
             <rect width=\"1000\" height=\"480\" fill=\"#07090d\"/>\n"
        );
        for x in (0..=1000).step_by(40) {
            s.push_str(&format!("<line x1=\"{x}\" y1=\"0\" x2=\"{x}\" y2=\"480\" stroke=\"#1b2130\" stroke-width=\"1\"/>"));
        }
        for y in (0..=480).step_by(40) {
            s.push_str(&format!("<line x1=\"0\" y1=\"{y}\" x2=\"1000\" y2=\"{y}\" stroke=\"#1b2130\" stroke-width=\"1\"/>"));
        }
        s.push_str(&format!(
            "<rect x=\"0\" y=\"{GROUND_Y}\" width=\"1000\" height=\"{}\" fill=\"#12151e\"/>\
             <line x1=\"0\" y1=\"{GROUND_Y}\" x2=\"1000\" y2=\"{GROUND_Y}\" stroke=\"#f97316\" stroke-width=\"2\"/>\n",
            480.0 - GROUND_Y
        ));
        for bar in &self.barriers {
            s.push_str(&format!(
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#24161a\" stroke=\"#ef4444\" stroke-width=\"2\"/>\n",
                bar.x, bar.y, bar.w, bar.h
            ));
        }
        for b in &self.beams {
            let a = &self.nodes[b.a];
            let c = &self.nodes[b.b];
            if b.broken {
                s.push_str(&format!(
                    "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"#ef4444\" stroke-opacity=\"0.35\" stroke-dasharray=\"5 5\" stroke-width=\"1.5\"/>\n",
                    a.x, a.y, c.x, c.y
                ));
            } else {
                let r = (b.strain / b.max_strain.max(0.01)).clamp(0.0, 1.0);
                let col = if r < 0.45 { "#10b981" } else if r < 0.78 { "#f59e0b" } else { "#ef4444" };
                s.push_str(&format!(
                    "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{col}\" stroke-width=\"3.2\" stroke-linecap=\"round\"/>\n",
                    a.x, a.y, c.x, c.y
                ));
            }
        }
        for n in &self.nodes {
            if n.wheel {
                s.push_str(&format!(
                    "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"{:.1}\" fill=\"#181c28\" stroke=\"#f97316\" stroke-width=\"4\"/>\
                     <circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"4.5\" fill=\"#22d3ee\"/>\n",
                    n.x, n.y, n.radius, n.x, n.y
                ));
            } else {
                let col = if n.pinned { "#f59e0b" } else { "#eef2f7" };
                s.push_str(&format!(
                    "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"{:.1}\" fill=\"{col}\"/>\n",
                    n.x, n.y, n.radius * 0.72
                ));
            }
        }
        let ov = self.overrides.summary();
        let hud = format!(
            "RUSTYBLOOD  |  preset={}  |  frame={}/{}  |  ticks={}  |  peak={:.1}G  |  broken={}/{}  |  digest={}..  |  set={}",
            self.preset, frame, total_frames, self.ticks, self.peak_g, self.broken_count, self.beams.len(), &digest[..12], ov
        );
        let safe_hud = hud.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;");
        s.push_str(&format!(
            "<rect x=\"14\" y=\"12\" width=\"972\" height=\"32\" rx=\"8\" fill=\"#12151e\" fill-opacity=\"0.92\" stroke=\"#262d3d\"/>\
             <text x=\"26\" y=\"32\" fill=\"#eef2f7\" font-family=\"ui-monospace,Consolas,monospace\" font-size=\"12\">{safe_hud}</text>\n</svg>\n"
        ));
        s
    }

    pub(crate) fn to_json(&self) -> String {
        let digest = self.state_digest();
        let nodes_j = self.nodes.iter().map(|n| {
            format!("{{\"x\":{:.2},\"y\":{:.2},\"vx\":{:.1},\"vy\":{:.1},\"p\":{},\"w\":{},\"r\":{:.1}}}", n.x, n.y, n.vx, n.vy, n.pinned, n.wheel, n.radius)
        }).collect::<Vec<_>>().join(",");
        let beams_j = self.beams.iter().map(|b| {
            format!("{{\"a\":{},\"b\":{},\"s\":{:.3},\"m\":{:.3},\"br\":{}}}", b.a, b.b, b.strain, b.max_strain, b.broken)
        }).collect::<Vec<_>>().join(",");
        let bars_j = self.barriers.iter().map(|r| {
            format!("{{\"x\":{:.1},\"y\":{:.1},\"w\":{:.1},\"h\":{:.1}}}", r.x, r.y, r.w, r.h)
        }).collect::<Vec<_>>().join(",");
        let sparks_j = self.recent_snaps.iter().map(|p| format!("{{\"x\":{:.1},\"y\":{:.1}}}", p.x, p.y)).collect::<Vec<_>>().join(",");
        let mods_j = self.active_mods.iter().map(|m| format!("\"{}\"", json_escape(m))).collect::<Vec<_>>().join(",");
        let grab_j = match self.grab_idx {
            Some(i) => format!("{{\"idx\":{i},\"x\":{:.1},\"y\":{:.1}}}", self.grab_x, self.grab_y),
            None => "null".into(),
        };
        format!(
            "{{\"preset\":\"{}\",\"digest\":\"{digest}\",\"w\":{WORLD_W},\"ground_y\":{GROUND_Y},\"ticks\":{},\"peak_g\":{:.2},\"max_strain\":{:.3},\"broken\":{},\"total_beams\":{},\"mods\":[{mods_j}],\"grab\":{grab_j},\"nodes\":[{nodes_j}],\"beams\":[{beams_j}],\"barriers\":[{bars_j}],\"sparks\":[{sparks_j}]}}",
            json_escape(&self.preset), self.ticks, self.peak_g, self.max_strain_seen, self.broken_count, self.beams.len()
        )
    }
}

// --- Step 3: Deterministic input-log replay recorder & verifier ---
const MAX_REPLAY_FRAMES: usize = 600;

#[derive(Clone, Debug)]
pub(crate) struct InputFrame {
    pub(crate) steps: usize,
    pub(crate) drive: i32,
    pub(crate) shockwave: bool,
    pub(crate) grab: Option<(usize, f64, f64)>,
    pub(crate) mod_toggle: Option<String>,
}

#[derive(Clone, Debug)]
pub(crate) struct ReplayRecorder {
    pub(crate) preset: String,
    pub(crate) blueprint_raw: Option<String>,
    pub(crate) initial_mods: BTreeSet<String>,
    pub(crate) frames: Vec<InputFrame>,
}

#[derive(Clone, Debug)]
pub(crate) struct ReplayVerification {
    pub(crate) matched: bool,
    pub(crate) expected_digest: String,
    pub(crate) actual_digest: String,
    pub(crate) frames: usize,
    pub(crate) ticks: u64,
    pub(crate) peak_g: f64,
    pub(crate) broken: usize,
    pub(crate) total_beams: usize,
}

impl ReplayRecorder {
    pub(crate) fn for_preset(preset: &str, mods: BTreeSet<String>) -> Self {
        Self { preset: preset.into(), blueprint_raw: None, initial_mods: mods, frames: Vec::new() }
    }

    pub(crate) fn for_blueprint(name: &str, raw: &str, mods: BTreeSet<String>) -> Self {
        Self { preset: name.into(), blueprint_raw: Some(raw.into()), initial_mods: mods, frames: Vec::new() }
    }

    pub(crate) fn record(&mut self, frame: InputFrame) {
        // shortcut: cap replay ring at 600 frames (~20s @ 30 Hz UI poll); switch to chunked file storage for long drives.
        if self.frames.len() < MAX_REPLAY_FRAMES {
            self.frames.push(frame);
        }
    }

    pub(crate) fn to_json(&self, final_digest: &str) -> String {
        let mods_j = self.initial_mods.iter().map(|m| format!("\"{}\"", json_escape(m))).collect::<Vec<_>>().join(",");
        let bp_field = match &self.blueprint_raw {
            Some(r) => format!(",\"blueprint_raw\":\"{}\"", json_escape(r)),
            None => String::new(),
        };
        let frames_j = self.frames.iter().map(|f| {
            let mut extra = String::new();
            if let Some((i, gx, gy)) = f.grab {
                extra.push_str(&format!(",\"gi\":{i},\"gx\":{gx:.1},\"gy\":{gy:.1}"));
            }
            if let Some(m) = &f.mod_toggle {
                extra.push_str(&format!(",\"mt\":\"{}\"", json_escape(m)));
            }
            format!("{{\"s\":{},\"d\":{},\"sw\":{}{extra}}}", f.steps, f.drive, f.shockwave)
        }).collect::<Vec<_>>().join(",");
        format!(
            "{{\"version\":1,\"preset\":\"{}\"{bp_field},\"mods\":[{mods_j}],\"digest\":\"{final_digest}\",\"frames\":[{frames_j}]}}",
            json_escape(&self.preset)
        )
    }
}

pub(crate) fn snapshot_preset_at(preset: &str, mods: BTreeSet<String>, at_frame: usize, ov: SimOverrides) -> PhysicsWorld {
    let target = at_frame.min(MAX_REPLAY_FRAMES);
    let mut w = PhysicsWorld::from_preset(preset, mods);
    let drive = ov.drive_override.unwrap_or(0);
    let sw_at = ov.shockwave_at;
    w.overrides = ov;
    for i in 0..target {
        w.step(2, drive, sw_at == Some(i));
    }
    w
}

pub(crate) fn snapshot_replay_at(raw: &str, at_frame: usize, ov: SimOverrides) -> Result<(PhysicsWorld, usize, usize), String> {
    let root = parse_json(raw)?;
    let obj = root.as_obj()?;
    let preset = obj.get("preset").ok_or("replay missing preset")?.as_str()?;
    let mut mods = BTreeSet::new();
    if let Some(m_arr) = obj.get("mods") {
        for mv in m_arr.as_arr()? { mods.insert(mv.as_str()?.to_owned()); }
    }
    let mut w = match obj.get("blueprint_raw").and_then(|v| v.as_str().ok()) {
        Some(bp_raw) => PhysicsWorld::from_blueprint_json(bp_raw, mods)?,
        None => PhysicsWorld::from_preset(preset, mods),
    };
    let f_arr = obj.get("frames").ok_or("replay missing frames")?.as_arr()?;
    if f_arr.len() > MAX_REPLAY_FRAMES {
        return Err(format!("replay has {} frames (max {MAX_REPLAY_FRAMES})", f_arr.len()));
    }
    let drive_ov = ov.drive_override;
    let sw_at = ov.shockwave_at;
    w.overrides = ov;
    let total = f_arr.len();
    let limit = at_frame.min(total);
    for (idx, fv) in f_arr.iter().take(limit).enumerate() {
        let fm = fv.as_obj()?;
        let steps = fm.get("s").and_then(|v| v.as_u64().ok()).unwrap_or(2).min(4) as usize;
        if let Some(mt) = fm.get("mt").and_then(|v| v.as_str().ok()) {
            if !w.active_mods.remove(mt) { w.active_mods.insert(mt.to_owned()); }
        }
        if steps == 0 { continue; }
        let drive = drive_ov.unwrap_or(fm.get("d").and_then(|v| v.as_f64().ok()).unwrap_or(0.0).round() as i32);
        if !(-1..=1).contains(&drive) { return Err(format!("invalid drive value {drive}")); }
        let sw = fm.get("sw").and_then(|v| v.as_bool().ok()).unwrap_or(false) || sw_at == Some(idx);
        if let Some(gi_v) = fm.get("gi") {
            let gi = gi_v.as_u64()? as usize;
            let gx = fm.get("gx").ok_or("grab missing gx")?.as_f64()?;
            let gy = fm.get("gy").ok_or("grab missing gy")?.as_f64()?;
            if gi >= w.nodes.len() || !gx.is_finite() || !gy.is_finite() {
                return Err("invalid grab frame".into());
            }
            w.grab_idx = Some(gi); w.grab_x = gx; w.grab_y = gy;
        } else {
            w.grab_idx = None;
        }
        w.step(steps, drive, sw);
    }
    Ok((w, limit, total))
}

pub(crate) fn verify_replay_json(raw: &str) -> Result<ReplayVerification, String> {
    let root = parse_json(raw)?;
    let obj = root.as_obj()?;
    let preset = obj.get("preset").ok_or("replay missing preset")?.as_str()?;
    let expected = obj.get("digest").ok_or("replay missing digest")?.as_str()?;
    let mut mods = BTreeSet::new();
    if let Some(m_arr) = obj.get("mods") {
        for mv in m_arr.as_arr()? { mods.insert(mv.as_str()?.to_owned()); }
    }
    let mut w = match obj.get("blueprint_raw").and_then(|v| v.as_str().ok()) {
        Some(bp_raw) => PhysicsWorld::from_blueprint_json(bp_raw, mods)?,
        None => PhysicsWorld::from_preset(preset, mods),
    };
    let f_arr = obj.get("frames").ok_or("replay missing frames")?.as_arr()?;
    if f_arr.len() > MAX_REPLAY_FRAMES {
        return Err(format!("replay has {} frames (max {MAX_REPLAY_FRAMES})", f_arr.len()));
    }
    for fv in f_arr {
        let fm = fv.as_obj()?;
        let steps = fm.get("s").and_then(|v| v.as_u64().ok()).unwrap_or(2).min(4) as usize;
        if let Some(mt) = fm.get("mt").and_then(|v| v.as_str().ok()) {
            if !w.active_mods.remove(mt) { w.active_mods.insert(mt.to_owned()); }
        }
        if steps == 0 { continue; }
        let drive = fm.get("d").and_then(|v| v.as_f64().ok()).unwrap_or(0.0).round() as i32;
        if !(-1..=1).contains(&drive) { return Err(format!("invalid drive value {drive}")); }
        let sw = fm.get("sw").and_then(|v| v.as_bool().ok()).unwrap_or(false);
        if let Some(gi_v) = fm.get("gi") {
            let gi = gi_v.as_u64()? as usize;
            let gx = fm.get("gx").ok_or("grab missing gx")?.as_f64()?;
            let gy = fm.get("gy").ok_or("grab missing gy")?.as_f64()?;
            if gi >= w.nodes.len() || !gx.is_finite() || !gy.is_finite() {
                return Err("invalid grab frame".into());
            }
            w.grab_idx = Some(gi);
            w.grab_x = gx;
            w.grab_y = gy;
        } else {
            w.grab_idx = None;
        }
        w.step(steps, drive, sw);
    }
    let actual = w.state_digest();
    Ok(ReplayVerification {
        matched: crate::core::const_time_eq(&actual, expected),
        expected_digest: expected.to_owned(),
        actual_digest: actual,
        frames: f_arr.len(),
        ticks: w.ticks,
        peak_g: w.peak_g,
        broken: w.broken_count,
        total_beams: w.beams.len(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn buggy_drives_stays_finite_and_crashes_into_barrier() {
        let mut w = PhysicsWorld::from_preset("buggy", BTreeSet::new());
        let start_x = w.nodes[0].x;
        for _ in 0..80 { w.step(2, 1, false); }
        assert!(w.nodes.iter().all(|n| n.x.is_finite() && n.y.is_finite()));
        assert!(w.nodes[0].x > start_x + 120.0, "buggy should accelerate rightward");
        assert!(w.peak_g > 0.5);
    }

    #[test]
    fn bridge_snaps_under_shockwave_and_fragile_glass() {
        let mut mods = BTreeSet::new();
        mods.insert("fragile_glass".into());
        let mut w = PhysicsWorld::from_preset("bridge", mods);
        w.step(1, 0, true);
        for _ in 0..40 { w.step(2, 0, false); }
        assert!(w.broken_count > 0, "fragile bridge should snap beams under shockwave");
    }

    #[test]
    fn blueprint_validator_blocks_nan_negative_mass_and_bloat() {
        assert!(validate_blueprint(8, 15, 1.5, 900.0).is_ok());
        assert!(validate_blueprint(8, 15, -1.0, 900.0).is_err());
        assert!(validate_blueprint(8, 15, f64::NAN, 900.0).is_err());
        assert!(validate_blueprint(500, 15, 1.0, 900.0).is_err());
        assert!(validate_blueprint(8, 15, 1.0, 99999.0).is_err());
    }

    #[test]
    fn custom_json_blueprint_loader_accepts_valid_and_rejects_bad() {
        let ok_json = r#"{"name":"cart","nodes":[{"x":150,"y":410,"mass":3,"wheel":true},{"x":260,"y":410,"mass":3,"wheel":true},{"x":205,"y":340,"mass":2}],"beams":[{"a":0,"b":1,"k":700},{"a":0,"b":2,"k":700},{"a":1,"b":2,"k":700}]}"#;
        let w = PhysicsWorld::from_blueprint_json(ok_json, BTreeSet::new()).unwrap();
        assert_eq!(w.nodes.len(), 3);
        assert_eq!(w.beams.len(), 3);

        assert!(PhysicsWorld::from_blueprint_json(r#"{"nodes":[{"x":100,"y":200,"mass":-5}],"beams":[]}"#, BTreeSet::new()).is_err());
        assert!(PhysicsWorld::from_blueprint_json(r#"{"nodes":[{"x":100,"y":200,"mass":2}],"beams":[{"a":0,"b":0,"k":500}]}"#, BTreeSet::new()).is_err());
        assert!(PhysicsWorld::from_blueprint_json(r#"{"nodes":[{"x":100,"y":200,"mass":2},{"x":200,"y":200,"mass":2}],"beams":[{"a":0,"b":1,"k":99999}]}"#, BTreeSet::new()).is_err());
    }

    #[test]
    fn deterministic_replay_matches_exact_digest_and_catches_tamper() {
        let mut w = PhysicsWorld::from_preset("buggy", BTreeSet::new());
        let mut rec = ReplayRecorder::for_preset("buggy", BTreeSet::new());
        for i in 0..25 {
            let sw = i == 5;
            let grab = if i == 10 { Some((6usize, 260.0, 260.0)) } else { None };
            if let Some((gi, gx, gy)) = grab { w.grab_idx = Some(gi); w.grab_x = gx; w.grab_y = gy; } else { w.grab_idx = None; }
            w.step(2, 1, sw);
            rec.record(InputFrame { steps: 2, drive: 1, shockwave: sw, grab, mod_toggle: None });
        }
        let json = rec.to_json(&w.state_digest());
        let v = verify_replay_json(&json).unwrap();
        assert!(v.matched, "expected bit-identical replay digest");
        assert_eq!(v.ticks, w.ticks);

        let tampered = json.replacen("\"d\":1", "\"d\":0", 1);
        let tv = verify_replay_json(&tampered).unwrap();
        assert!(tv.matched == false);
        assert!(verify_replay_json("{\"preset\":\"buggy\"}").is_err());
    }

    #[test]
    fn snapshot_at_and_live_set_overrides_are_deterministic_and_clamped() {
        let mut ov = SimOverrides::default();
        ov.apply_kv("gravity=170").unwrap();
        ov.apply_kv("torque=2.5").unwrap();
        ov.apply_kv("strain_mult=0.4").unwrap();
        ov.apply_kv("shockwave_at=2").unwrap();
        assert!(ov.apply_kv("gravity=-5").is_err());
        assert!(ov.apply_kv("gravity=NaN").is_err());
        assert!(ov.apply_kv("bogus=1").is_err());

        let w1 = snapshot_preset_at("bridge", BTreeSet::new(), 24, ov.clone());
        let w2 = snapshot_preset_at("bridge", BTreeSet::new(), 24, ov);
        assert_eq!(w1.state_digest(), w2.state_digest(), "--at snapshot must be bit-deterministic");
        assert!(w1.broken_count > 0, "fragile strain_mult + shockwave_at should snap bridge beams");
        let svg = w1.to_svg(24, 24);
        assert!(svg.starts_with("<svg ") && svg.contains("RUSTYBLOOD") && svg.contains("gravity=170.0"));

        let mut rec = ReplayRecorder::for_preset("buggy", BTreeSet::new());
        let mut live = PhysicsWorld::from_preset("buggy", BTreeSet::new());
        for i in 0..10 {
            live.step(2, 1, i == 3);
            rec.record(InputFrame { steps: 2, drive: 1, shockwave: i == 3, grab: None, mod_toggle: None });
        }
        let mid_digest = {
            let mut m = PhysicsWorld::from_preset("buggy", BTreeSet::new());
            for i in 0..5 { m.step(2, 1, i == 3); }
            m.state_digest()
        };
        let rj = rec.to_json(&live.state_digest());
        let (snapped, at, tot) = snapshot_replay_at(&rj, 5, SimOverrides::default()).unwrap();
        assert_eq!((at, tot), (5, 10));
        assert_eq!(snapped.state_digest(), mid_digest);
    }
}
