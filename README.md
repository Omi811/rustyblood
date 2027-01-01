# RUSTYBLOOD — Soft-Body Physics & Open Mod Workshop Engine

*BeamNG-style soft-body node-beam physics + Rockstar systemic sandbox feel + Steam Workshop-style open safe modding — powered by **BloodSeal**'s core crypto, Wasmtime sandbox, and formal verification primitives.*

Separate sibling project to **[Omi811/bloodseal](https://github.com/Omi811/bloodseal)**.

## What's Inside (Step 1 + Step 2 + Step 3)

- **Step 1 (`src/physics.rs` + `src/studio.html`):**
  - Authoritative Rust fixed-timestep (`1/60s`, 8 sub-steps) Hooke's law springs, damping, **plastic crumpling**, **stress snapping + sparks**, solid crash barriers, and **BeamNG-style mouse node grabber**.
  - 4 built-in presets: `Buggy` (`A`/`D` drive, `Space` boost), `Bridge`, `Tower`, `Wall`.
  - Workshop safe mods (`Moon Gravity`, `Turbo Torque`, `Steel Chassis`, `Fragile Glass`) + BloodSeal-blocked malware/cheat mods (rogue `fs-delete` WIT component, infinite-loop fuel kill, negative-mass blueprint).
  - **Ed25519 Signed Crash Receipts** + tamper-evident SHA-256 hash-chained log (`src/core.rs`, extracted from BloodSeal).
- **Step 2 (`blood-physics/` + `from_blueprint_json`):**
  - Real **Blood `v0.0.28`** `verify.Model` package proving bounded energy, monotonic damage, `broken <= total_beams`, and mutation check proving unclamped springs explode.
  - Live **Custom JSON Blueprint Loader & Validator** (see `blueprints/starter_cart.json`) rejecting `mass <= 0`, `NaN`/inf, `k > 2500`, self-loops, bad indices, and oversized graphs.
- **Step 3 (`src/helium.rs` + deterministic replay in `src/physics.rs`):**
  - **Helium Blueprint Maker:** Natural-language prompt → JSON blueprint via `gemini-helium` (`curl --config -` stdin so `GEMINI_API_KEY` stays off process argv), with honest offline templates when no key is set. Every blueprint passes `from_blueprint_json`.
  - **Deterministic Replay Engine:** Records tick-exact inputs (drive, shockwave, rounded node grabs, mid-air mod toggles) and computes an IEEE-754 bit-exact SHA-256 state digest (`GET /api/replay`, `POST /api/replay/verify`, `POST /api/replay/at`, `verify-replay --file F`, live playback + scrubber + tamper check).
  - **Bloodshot-Style Snapshot & Live Tuning (`snapshot --at N --set k=v --svg out.svg`):** Deterministically jumps to any frame of a replay or preset with live overrides (`gravity`, `torque`, `strain_mult`, `shockwave_at`, `drive`) and exports a crisp vector SVG crash frame with zero extra crates.

## Quick Start

```powershell
# Start RUSTYBLOOD Studio on http://127.0.0.1:7878
cargo test
cargo run -- serve --port 7878

# Validate a Workshop blueprint from CLI
cargo run -- validate-blueprint --file blueprints\starter_cart.json

# Verify physics invariants in Blood
cd blood-physics
blood check
blood test --engine vm
```

## License

MIT — © 2026 Om Panchal
