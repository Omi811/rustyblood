//! Step 3: Helium (`gemini-helium`) Blueprint Maker with honest offline fallback.
//! Reads `GEMINI_API_KEY` from the environment only; passes the bearer token via
//! `curl --config -` stdin so secrets never appear in process argv or logs.

use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::io::Write;
use std::process::{Command, Stdio};

use crate::core::{json_escape, parse_json};
use crate::physics::PhysicsWorld;

pub(crate) struct GeneratedBlueprint {
    pub(crate) source: String,
    pub(crate) json: String,
    pub(crate) note: String,
}

fn strip_code_fences(raw: &str) -> &str {
    let t = raw.trim();
    let Some(rest) = t.strip_prefix("```") else { return t; };
    let after_lang = rest.split_once('\n').map(|(_, body)| body).unwrap_or(rest);
    after_lang.rsplit_once("```").map(|(body, _)| body).unwrap_or(after_lang).trim()
}

fn offline_template(prompt: &str) -> (&'static str, &'static str) {
    let p = prompt.to_ascii_lowercase();
    if p.contains("bridge") || p.contains("truss") || p.contains("span") {
        ("bridge-span", r#"{
  "name": "helium-bridge",
  "nodes": [
    { "x": 140, "y": 300, "mass": 2.2, "pinned": true },
    { "x": 320, "y": 300, "mass": 2.4 },
    { "x": 500, "y": 300, "mass": 12.0, "radius": 12 },
    { "x": 680, "y": 300, "mass": 2.4 },
    { "x": 860, "y": 300, "mass": 2.2, "pinned": true },
    { "x": 320, "y": 215, "mass": 1.6 },
    { "x": 500, "y": 195, "mass": 1.6 },
    { "x": 680, "y": 215, "mass": 1.6 }
  ],
  "beams": [
    { "a": 0, "b": 1, "k": 880, "max_strain": 0.30 },
    { "a": 1, "b": 2, "k": 880, "max_strain": 0.30 },
    { "a": 2, "b": 3, "k": 880, "max_strain": 0.30 },
    { "a": 3, "b": 4, "k": 880, "max_strain": 0.30 },
    { "a": 0, "b": 5, "k": 760, "max_strain": 0.28 },
    { "a": 5, "b": 6, "k": 760, "max_strain": 0.28 },
    { "a": 6, "b": 7, "k": 760, "max_strain": 0.28 },
    { "a": 7, "b": 4, "k": 760, "max_strain": 0.28 },
    { "a": 1, "b": 5, "k": 740, "max_strain": 0.28 },
    { "a": 2, "b": 6, "k": 740, "max_strain": 0.28 },
    { "a": 3, "b": 7, "k": 740, "max_strain": 0.28 },
    { "a": 1, "b": 6, "k": 650, "max_strain": 0.26 },
    { "a": 3, "b": 6, "k": 650, "max_strain": 0.26 }
  ]
}"#)
    } else if p.contains("tower") || p.contains("tall") || p.contains("skyscraper") || p.contains("glass") {
        ("tall-tower", r#"{
  "name": "helium-tower",
  "nodes": [
    { "x": 420, "y": 446, "mass": 2.0, "pinned": true },
    { "x": 540, "y": 446, "mass": 2.0, "pinned": true },
    { "x": 425, "y": 355, "mass": 1.8 },
    { "x": 535, "y": 355, "mass": 1.8 },
    { "x": 432, "y": 265, "mass": 1.6 },
    { "x": 528, "y": 265, "mass": 1.6 },
    { "x": 442, "y": 178, "mass": 1.4 },
    { "x": 518, "y": 178, "mass": 1.4 },
    { "x": 480, "y": 110, "mass": 1.1 }
  ],
  "beams": [
    { "a": 0, "b": 2, "k": 820, "max_strain": 0.24 },
    { "a": 1, "b": 3, "k": 820, "max_strain": 0.24 },
    { "a": 2, "b": 3, "k": 780, "max_strain": 0.24 },
    { "a": 0, "b": 3, "k": 620, "max_strain": 0.22 },
    { "a": 1, "b": 2, "k": 620, "max_strain": 0.22 },
    { "a": 2, "b": 4, "k": 780, "max_strain": 0.22 },
    { "a": 3, "b": 5, "k": 780, "max_strain": 0.22 },
    { "a": 4, "b": 5, "k": 740, "max_strain": 0.22 },
    { "a": 2, "b": 5, "k": 580, "max_strain": 0.20 },
    { "a": 3, "b": 4, "k": 580, "max_strain": 0.20 },
    { "a": 4, "b": 6, "k": 720, "max_strain": 0.20 },
    { "a": 5, "b": 7, "k": 720, "max_strain": 0.20 },
    { "a": 6, "b": 7, "k": 700, "max_strain": 0.20 },
    { "a": 4, "b": 7, "k": 560, "max_strain": 0.18 },
    { "a": 5, "b": 6, "k": 560, "max_strain": 0.18 },
    { "a": 6, "b": 8, "k": 640, "max_strain": 0.18 },
    { "a": 7, "b": 8, "k": 640, "max_strain": 0.18 }
  ]
}"#)
    } else if p.contains("ram") || p.contains("tank") || p.contains("heavy") || p.contains("armored") {
        ("battering-ram", r#"{
  "name": "helium-ram",
  "nodes": [
    { "x": 150, "y": 424, "mass": 4.8, "wheel": true, "radius": 24 },
    { "x": 270, "y": 424, "mass": 4.8, "wheel": true, "radius": 24 },
    { "x": 390, "y": 424, "mass": 4.8, "wheel": true, "radius": 24 },
    { "x": 145, "y": 362, "mass": 4.0 },
    { "x": 270, "y": 362, "mass": 4.0 },
    { "x": 395, "y": 362, "mass": 4.5 },
    { "x": 448, "y": 388, "mass": 6.5, "radius": 11 },
    { "x": 210, "y": 318, "mass": 3.0 },
    { "x": 345, "y": 318, "mass": 3.0 }
  ],
  "beams": [
    { "a": 0, "b": 1, "k": 900, "max_strain": 0.50 },
    { "a": 1, "b": 2, "k": 900, "max_strain": 0.50 },
    { "a": 0, "b": 3, "k": 920, "max_strain": 0.48 },
    { "a": 1, "b": 4, "k": 920, "max_strain": 0.48 },
    { "a": 2, "b": 5, "k": 920, "max_strain": 0.48 },
    { "a": 0, "b": 4, "k": 820, "max_strain": 0.48 },
    { "a": 1, "b": 3, "k": 820, "max_strain": 0.48 },
    { "a": 1, "b": 5, "k": 820, "max_strain": 0.48 },
    { "a": 2, "b": 4, "k": 820, "max_strain": 0.48 },
    { "a": 3, "b": 4, "k": 1150, "max_strain": 0.45 },
    { "a": 4, "b": 5, "k": 1150, "max_strain": 0.45 },
    { "a": 3, "b": 7, "k": 950, "max_strain": 0.42 },
    { "a": 4, "b": 7, "k": 880, "max_strain": 0.42 },
    { "a": 4, "b": 8, "k": 880, "max_strain": 0.42 },
    { "a": 5, "b": 8, "k": 950, "max_strain": 0.42 },
    { "a": 7, "b": 8, "k": 1000, "max_strain": 0.42 },
    { "a": 5, "b": 6, "k": 1100, "max_strain": 0.36 },
    { "a": 2, "b": 6, "k": 980, "max_strain": 0.36 },
    { "a": 8, "b": 6, "k": 860, "max_strain": 0.32 }
  ]
}"#)
    } else {
        ("rally-buggy", r#"{
  "name": "helium-rally",
  "nodes": [
    { "x": 150, "y": 424, "mass": 3.4, "wheel": true, "radius": 24 },
    { "x": 340, "y": 424, "mass": 3.4, "wheel": true, "radius": 24 },
    { "x": 145, "y": 358, "mass": 2.0 },
    { "x": 245, "y": 358, "mass": 2.2 },
    { "x": 350, "y": 362, "mass": 1.8 },
    { "x": 398, "y": 378, "mass": 1.2 },
    { "x": 190, "y": 304, "mass": 1.4 },
    { "x": 292, "y": 304, "mass": 1.4 }
  ],
  "beams": [
    { "a": 0, "b": 1, "k": 540, "max_strain": 0.48 },
    { "a": 0, "b": 2, "k": 720, "max_strain": 0.46 },
    { "a": 0, "b": 3, "k": 700, "max_strain": 0.46 },
    { "a": 1, "b": 3, "k": 700, "max_strain": 0.46 },
    { "a": 1, "b": 4, "k": 720, "max_strain": 0.46 },
    { "a": 2, "b": 3, "k": 960, "max_strain": 0.36 },
    { "a": 3, "b": 4, "k": 960, "max_strain": 0.36 },
    { "a": 2, "b": 6, "k": 740, "max_strain": 0.25 },
    { "a": 3, "b": 6, "k": 600, "max_strain": 0.24 },
    { "a": 3, "b": 7, "k": 600, "max_strain": 0.24 },
    { "a": 4, "b": 7, "k": 650, "max_strain": 0.22 },
    { "a": 6, "b": 7, "k": 760, "max_strain": 0.24 },
    { "a": 4, "b": 5, "k": 560, "max_strain": 0.21 },
    { "a": 1, "b": 5, "k": 480, "max_strain": 0.20 },
    { "a": 7, "b": 5, "k": 400, "max_strain": 0.19 }
  ]
}"#)
    }
}

fn call_gemini_live(api_key: &str, model: &str, prompt: &str) -> Result<String, String> {
    let sys = "You output ONLY valid JSON blueprints for a 2D soft-body node-beam physics engine (world x: 40..760, y: 80..446, ground at y=456, obstacle at x=800). Schema: {\"name\":\"short-slug\",\"nodes\":[{\"x\":number,\"y\":number,\"mass\":0.5..20,\"wheel\":bool,\"pinned\":bool,\"radius\":6..28}],\"beams\":[{\"a\":int,\"b\":int,\"k\":300..1500,\"max_strain\":0.15..0.55}]}. Keep <= 24 nodes and <= 50 beams. Make vehicles triangulated with 2-3 wheels near y=424; pin bottom nodes for bridges/towers. No markdown, no commentary.";
    let req_body = format!(
        "{{\"model\":\"{}\",\"temperature\":0.3,\"messages\":[{{\"role\":\"system\",\"content\":\"{}\"}},{{\"role\":\"user\",\"content\":\"{}\"}}]}}",
        json_escape(model), json_escape(sys), json_escape(prompt)
    );
    // Non-secret request body goes to a temp file; secret Bearer header flows over stdin only.
    let tmp_path = env::temp_dir().join(format!("rb_helium_{}.json", std::process::id()));
    fs::write(&tmp_path, req_body.as_bytes()).map_err(|e| e.to_string())?;
    let curl_bin = if cfg!(windows) { "curl.exe" } else { "curl" };
    let mut child = Command::new(curl_bin)
        .args(["-sS", "--max-time", "30", "--config", "-"])
        .stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped())
        .spawn()
        .map_err(|e| { let _ = fs::remove_file(&tmp_path); format!("curl launch failed: {e}") })?;
    let cfg = format!(
        "url = \"https://generativelanguage.googleapis.com/v1beta/openai/chat/completions\"\nheader = \"Content-Type: application/json\"\nheader = \"Authorization: Bearer {}\"\ndata-binary = \"@{}\"\n",
        api_key.replace('\\', "\\\\").replace('"', "\\\""),
        tmp_path.to_string_lossy().replace('\\', "/")
    );
    if let Some(mut stdin) = child.stdin.take() {
        let _ = stdin.write_all(cfg.as_bytes());
    }
    let out = child.wait_with_output().map_err(|e| format!("curl wait failed: {e}"));
    let _ = fs::remove_file(&tmp_path);
    let out = out?;
    if !out.status.success() {
        return Err(format!("curl failed: {}", String::from_utf8_lossy(&out.stderr).trim()));
    }
    let body = String::from_utf8_lossy(&out.stdout);
    let parsed = parse_json(&body).map_err(|e| format!("bad API JSON: {e}"))?;
    let root_obj = match &parsed {
        crate::core::Json::Obj(m) => m,
        crate::core::Json::Arr(xs) => xs.first().and_then(|v| v.as_obj().ok()).ok_or("unexpected empty/non-object API array")?,
        _ => return Err("unexpected API response type".into()),
    };
    if let Some(err) = root_obj.get("error") {
        let msg = err.as_obj().ok().and_then(|m| m.get("message")).and_then(|v| v.as_str().ok()).unwrap_or("API error");
        return Err(format!("Gemini API error: {msg}"));
    }
    let content = root_obj.get("choices").ok_or("missing choices")?
        .as_arr()?.first().ok_or("empty choices")?
        .as_obj()?.get("message").ok_or("missing message")?
        .as_obj()?.get("content").ok_or("missing content")?
        .as_str()?;
    Ok(strip_code_fences(content).to_owned())
}

pub(crate) fn generate_blueprint(prompt: &str, force_offline: bool) -> Result<GeneratedBlueprint, String> {
    let trimmed = prompt.trim();
    if trimmed.is_empty() {
        return Err("prompt cannot be empty".into());
    }
    // shortcut: 1-shot generation with strict validation; add counterexample self-repair loop once live quota tests are wired.
    let model = env::var("RUSTYBLOOD_LLM_MODEL").unwrap_or_else(|_| "gemini-helium".into());
    if !force_offline {
        if let Ok(key) = env::var("GEMINI_API_KEY") {
            if !key.trim().is_empty() {
                let bp = call_gemini_live(key.trim(), &model, trimmed)?;
                let w = PhysicsWorld::from_blueprint_json(&bp, BTreeSet::new())
                    .map_err(|e| format!("{} output rejected by invariant validator: {e}", model))?;
                return Ok(GeneratedBlueprint {
                    source: model.clone(),
                    note: format!("Live {model} blueprint validated ({} nodes, {} beams).", w.nodes.len(), w.beams.len()),
                    json: bp,
                });
            }
        }
    }
    let (kind, tpl) = offline_template(trimmed);
    let w = PhysicsWorld::from_blueprint_json(tpl, BTreeSet::new())?;
    Ok(GeneratedBlueprint {
        source: "offline-template".into(),
        note: format!("Offline `{kind}` template validated ({} nodes, {} beams). Set GEMINI_API_KEY for live {model}.", w.nodes.len(), w.beams.len()),
        json: tpl.to_owned(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offline_templates_and_fence_stripper_are_valid() {
        assert_eq!(strip_code_fences("```json\n{\"a\":1}\n```"), "{\"a\":1}");
        for p in ["long rally buggy", "truss bridge span", "tall glass tower", "heavy armored battering ram"] {
            let (_kind, tpl) = offline_template(p);
            assert!(!tpl.is_empty());
            PhysicsWorld::from_blueprint_json(tpl, BTreeSet::new()).unwrap();
        }
        assert!(parse_json(r#"{"x":null,"s":"hi\u0021"}"#).is_ok());
        assert!(parse_json(r#"[{"error":{"code":404,"message":"not found"}}]"#).is_ok());
    }
}
