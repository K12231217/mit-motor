//! Governance policy and quota manifest loader (`governance/policy.json`, `governance/quotas.json`).
//!
//! Pure `std` minimal JSON parser so `software/xtask` keeps zero external crate dependencies.

use std::collections::BTreeMap;
use std::path::Path;

pub const POLICY_PATH: &str = "governance/policy.json";
pub const QUOTAS_PATH: &str = "governance/quotas.json";
/// Persistent per-worktree role marker written by `cargo xtask orchestrate`.
pub const SANDBOX_ROLE_PATH: &str = ".scratch/sandbox-role.json";

/// On-disk sandbox role fallback for shells that lost `MIT_MOTOR_ROLE` / `MIT_MOTOR_ALLOW_PATHS`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SandboxRole {
    pub role: String,
    pub allow_paths: Vec<String>,
    pub run_id: String,
}

impl SandboxRole {
    pub fn load_default() -> Option<Self> {
        Self::load_from(Path::new(SANDBOX_ROLE_PATH))
    }

    pub fn load_from(path: &Path) -> Option<Self> {
        let text = std::fs::read_to_string(path).ok()?;
        let json = parse_json(&text).ok()?;
        let role = json.get("role").and_then(Json::as_str)?.trim().to_string();
        if role.is_empty() {
            return None;
        }
        let allow_paths = json
            .get("allow_paths")
            .and_then(Json::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Json::as_str)
                    .map(|s| s.trim().replace('\\', "/"))
                    .filter(|s| !s.is_empty())
                    .collect()
            })
            .unwrap_or_default();
        let run_id = json
            .get("run_id")
            .and_then(Json::as_str)
            .unwrap_or_default()
            .to_string();
        Some(Self {
            role,
            allow_paths,
            run_id,
        })
    }

    pub fn write_to(
        path: &Path,
        role: &str,
        allow_paths: &[String],
        run_id: &str,
    ) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let paths = allow_paths
            .iter()
            .map(|p| format!("\"{}\"", json_escape(p)))
            .collect::<Vec<_>>()
            .join(", ");
        let body = format!(
            "{{\n  \"role\": \"{}\",\n  \"allow_paths\": [{}],\n  \"run_id\": \"{}\"\n}}\n",
            json_escape(role),
            paths,
            json_escape(run_id),
        );
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, body).map_err(|e| format!("cannot write {}: {e}", tmp.display()))?;
        std::fs::rename(&tmp, path).map_err(|e| format!("cannot install {}: {e}", path.display()))
    }
}

/// Sandbox roles the orchestrator may stamp; anything else starting with `sandbox` must fail closed.
pub const KNOWN_SANDBOX_ROLES: [&str; 3] = ["sandbox-prod", "sandbox-explore", "sandbox-probe"];

pub fn is_known_sandbox_role(role: &str) -> bool {
    KNOWN_SANDBOX_ROLES.contains(&role)
}

/// Split a comma/semicolon separated allowlist into normalized repo paths.
pub fn parse_path_list(raw: &str) -> Vec<String> {
    raw.split([',', ';'])
        .map(|item| item.trim().replace('\\', "/"))
        .filter(|item| !item.is_empty())
        .collect()
}

/// Environment wins when non-empty; otherwise fall back to the on-disk role marker.
pub fn resolve_role(env_role: Option<&str>, disk: Option<&SandboxRole>) -> String {
    if let Some(role) = env_role.map(str::trim).filter(|role| !role.is_empty()) {
        return role.to_string();
    }
    disk.map(|d| d.role.clone()).unwrap_or_default()
}

/// Environment wins when non-empty; otherwise fall back to the on-disk allowlist.
pub fn resolve_allow_paths(env_allow: Option<&str>, disk: Option<&SandboxRole>) -> Vec<String> {
    if let Some(raw) = env_allow.filter(|raw| !raw.trim().is_empty()) {
        return parse_path_list(raw);
    }
    disk.map(|d| d.allow_paths.clone()).unwrap_or_default()
}

/// Resolve the effective role: non-empty env var wins, otherwise the worktree marker.
pub fn runtime_role() -> String {
    let env = std::env::var("MIT_MOTOR_ROLE").ok();
    let disk = SandboxRole::load_default();
    resolve_role(env.as_deref(), disk.as_ref())
}

/// Machine-readable Tier-1 / Tier-2 / Adjudicator path policy loaded from `governance/policy.json`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Policy {
    pub tier1_frozen_paths: Vec<String>,
    pub tier2_locked_paths: Vec<String>,
    pub oracle_suffixes: Vec<String>,
    pub adjudicator_writable_paths: Vec<String>,
    pub business_code_prefixes: Vec<String>,
}

/// Per-symbol size/instruction/stack ceilings loaded from `governance/quotas.json`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SymbolQuota {
    pub prefix: String,
    pub max_bytes: Option<u64>,
    pub max_insns: Option<usize>,
    pub max_stack_bytes: Option<u64>,
}

/// All numeric ELF/ASM/stack quotas loaded from `governance/quotas.json`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Quotas {
    pub isr_stack_limit_bytes: u64,
    pub crate_stack_limit_bytes: BTreeMap<String, u64>,
    pub symbols: Vec<SymbolQuota>,
}

impl Policy {
    pub fn load() -> Result<Self, String> {
        Self::load_from(Path::new(POLICY_PATH))
    }

    pub fn load_from(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Self::parse(&text)
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let root = parse_json(text)?;
        Ok(Self {
            tier1_frozen_paths: root.string_list("tier1_frozen_paths")?,
            tier2_locked_paths: root.string_list("tier2_locked_paths")?,
            oracle_suffixes: root.string_list("oracle_suffixes")?,
            adjudicator_writable_paths: root.string_list("adjudicator_writable_paths")?,
            business_code_prefixes: root.string_list("business_code_prefixes")?,
        })
    }

    pub fn is_tier1(&self, path: &str) -> bool {
        matches_any(path, &self.tier1_frozen_paths)
    }

    pub fn is_tier2(&self, path: &str) -> bool {
        matches_any(path, &self.tier2_locked_paths)
    }

    pub fn is_oracle(&self, path: &str) -> bool {
        self.oracle_suffixes
            .iter()
            .any(|suffix| path.ends_with(suffix))
    }

    pub fn is_adjudicator_writable(&self, path: &str) -> bool {
        matches_any(path, &self.adjudicator_writable_paths) || self.is_oracle(path)
    }

    pub fn is_business_code(&self, path: &str) -> bool {
        path.ends_with(".rs")
            && !self.is_oracle(path)
            && matches_any(path, &self.business_code_prefixes)
    }
}

impl Quotas {
    pub fn load() -> Result<Self, String> {
        Self::load_from(Path::new(QUOTAS_PATH))
    }

    pub fn load_from(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Self::parse(&text)
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let root = parse_json(text)?;
        let isr_stack_limit_bytes = root.u64_field("isr_stack_limit_bytes")?;

        let mut crate_stack_limit_bytes = BTreeMap::new();
        if let Some(obj) = root
            .get("crate_stack_limit_bytes")
            .and_then(Json::as_object)
        {
            for (k, v) in obj {
                let n = v
                    .as_u64()
                    .ok_or_else(|| format!("crate_stack_limit_bytes.{k} must be an integer"))?;
                crate_stack_limit_bytes.insert(k.clone(), n);
            }
        }

        let mut symbols = Vec::new();
        if let Some(arr) = root.get("symbols").and_then(Json::as_array) {
            for entry in arr {
                let prefix = entry.string_field("prefix")?;
                let max_bytes = entry.get("max_bytes").and_then(Json::as_u64);
                let max_insns = entry
                    .get("max_insns")
                    .and_then(Json::as_u64)
                    .map(|n| n as usize);
                let max_stack_bytes = entry.get("max_stack_bytes").and_then(Json::as_u64);
                symbols.push(SymbolQuota {
                    prefix,
                    max_bytes,
                    max_insns,
                    max_stack_bytes,
                });
            }
        }

        Ok(Self {
            isr_stack_limit_bytes,
            crate_stack_limit_bytes,
            symbols,
        })
    }

    /// Match a demangled symbol against configured prefix quotas (strips trailing Rust hash `::h...`).
    pub fn find_symbol(&self, demangled: &str) -> Option<&SymbolQuota> {
        let normalized = strip_rust_hash(demangled);
        self.symbols
            .iter()
            .find(|q| normalized == q.prefix || demangled == q.prefix)
    }
}

/// Strip trailing Rust symbol disambiguator hash (`::h0123456789abcdef`) if present.
pub fn strip_rust_hash(sym: &str) -> &str {
    if let Some((head, tail)) = sym.rsplit_once("::h") {
        if tail.len() == 16 && tail.chars().all(|c| c.is_ascii_hexdigit()) {
            return head;
        }
    }
    sym
}

/// Match a normalized forward-slash repo path against a path entry (directory prefix or exact file).
pub fn matches_path(path: &str, entry: &str) -> bool {
    let norm_path = path.trim_start_matches("./");
    let norm_entry = entry.trim_start_matches("./");
    if norm_entry.ends_with('/') {
        norm_path.starts_with(norm_entry)
    } else {
        norm_path == norm_entry || norm_path.starts_with(&format!("{norm_entry}/"))
    }
}

pub fn matches_any(path: &str, entries: &[String]) -> bool {
    entries.iter().any(|entry| matches_path(path, entry))
}

/// Minimal JSON value tree for zero-dependency `xtask` manifest/receipt parsing.
#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    Str(String),
    Array(Vec<Json>),
    Object(BTreeMap<String, Json>),
}

impl Json {
    fn as_object(&self) -> Option<&BTreeMap<String, Json>> {
        match self {
            Json::Object(map) => Some(map),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&[Json]> {
        match self {
            Json::Array(arr) => Some(arr),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }

    fn as_u64(&self) -> Option<u64> {
        match self {
            Json::Number(n) if *n >= 0.0 && n.fract() == 0.0 => Some(*n as u64),
            _ => None,
        }
    }

    pub fn get(&self, key: &str) -> Option<&Json> {
        self.as_object()?.get(key)
    }

    pub fn string_field(&self, key: &str) -> Result<String, String> {
        self.get(key)
            .and_then(Json::as_str)
            .map(str::to_string)
            .ok_or_else(|| format!("missing or invalid string field `{key}`"))
    }

    pub fn bool_field(&self, key: &str) -> Result<bool, String> {
        self.get(key)
            .and_then(Json::as_bool)
            .ok_or_else(|| format!("missing or invalid bool field `{key}`"))
    }

    pub fn u64_field(&self, key: &str) -> Result<u64, String> {
        self.get(key)
            .and_then(Json::as_u64)
            .ok_or_else(|| format!("missing or invalid integer field `{key}`"))
    }

    pub fn string_list(&self, key: &str) -> Result<Vec<String>, String> {
        let arr = self
            .get(key)
            .and_then(Json::as_array)
            .ok_or_else(|| format!("missing or invalid array field `{key}`"))?;
        let mut out = Vec::with_capacity(arr.len());
        for item in arr {
            let s = item
                .as_str()
                .ok_or_else(|| format!("non-string element in `{key}`"))?;
            out.push(s.to_string());
        }
        Ok(out)
    }
}

pub fn parse_json(text: &str) -> Result<Json, String> {
    let mut parser = Parser {
        bytes: text.as_bytes(),
        pos: 0,
    };
    let val = parser.parse_value()?;
    parser.skip_ws();
    if parser.pos != parser.bytes.len() {
        return Err(format!("trailing JSON bytes at offset {}", parser.pos));
    }
    Ok(val)
}

pub fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_value(&mut self) -> Result<Json, String> {
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.parse_object(),
            Some(b'[') => self.parse_array(),
            Some(b'"') => self.parse_string().map(Json::Str),
            Some(b't') => self.expect_literal(b"true").map(|()| Json::Bool(true)),
            Some(b'f') => self.expect_literal(b"false").map(|()| Json::Bool(false)),
            Some(b'n') => self.expect_literal(b"null").map(|()| Json::Null),
            Some(b'-' | b'0'..=b'9') => self.parse_number(),
            Some(other) => Err(format!(
                "unexpected JSON byte `{}` at offset {}",
                other as char, self.pos
            )),
            None => Err("unexpected EOF in JSON".to_string()),
        }
    }

    fn expect_literal(&mut self, lit: &[u8]) -> Result<(), String> {
        if self.bytes[self.pos..].starts_with(lit) {
            self.pos += lit.len();
            Ok(())
        } else {
            Err(format!("invalid JSON literal at offset {}", self.pos))
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        if self.peek() != Some(b'"') {
            return Err(format!("expected `\"` at offset {}", self.pos));
        }
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            match b {
                b'"' => return Ok(out),
                b'\\' => {
                    if self.pos >= self.bytes.len() {
                        return Err("unterminated JSON escape".to_string());
                    }
                    let esc = self.bytes[self.pos];
                    self.pos += 1;
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            if self.pos + 4 > self.bytes.len() {
                                return Err("truncated \\u escape in JSON".to_string());
                            }
                            let hex = std::str::from_utf8(&self.bytes[self.pos..self.pos + 4])
                                .map_err(|e| format!("invalid \\u escape: {e}"))?;
                            let code = u32::from_str_radix(hex, 16)
                                .map_err(|e| format!("invalid \\u hex `{hex}`: {e}"))?;
                            self.pos += 4;
                            if let Some(ch) = char::from_u32(code) {
                                out.push(ch);
                            }
                        }
                        other => {
                            return Err(format!("unknown JSON escape `\\{}`", other as char));
                        }
                    }
                }
                _ => {
                    // Decode UTF-8 multi-byte sequences cleanly.
                    let start = self.pos - 1;
                    let width = utf8_char_width(b);
                    if start + width > self.bytes.len() {
                        return Err("truncated UTF-8 in JSON string".to_string());
                    }
                    let slice = std::str::from_utf8(&self.bytes[start..start + width])
                        .map_err(|e| format!("invalid UTF-8 in JSON string: {e}"))?;
                    out.push_str(slice);
                    self.pos = start + width;
                }
            }
        }
        Err("unterminated JSON string".to_string())
    }

    fn parse_number(&mut self) -> Result<Json, String> {
        let start = self.pos;
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if matches!(b, b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9') {
                self.pos += 1;
            } else {
                break;
            }
        }
        let raw = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|e| format!("invalid number UTF-8: {e}"))?;
        let val = raw
            .parse::<f64>()
            .map_err(|e| format!("invalid JSON number `{raw}`: {e}"))?;
        Ok(Json::Number(val))
    }

    fn parse_array(&mut self) -> Result<Json, String> {
        self.pos += 1; // '['
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(Json::Array(items));
        }
        loop {
            items.push(self.parse_value()?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b']') => {
                    self.pos += 1;
                    return Ok(Json::Array(items));
                }
                _ => return Err(format!("expected `,` or `]` at offset {}", self.pos)),
            }
        }
    }

    fn parse_object(&mut self) -> Result<Json, String> {
        self.pos += 1; // '{'
        let mut map = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(Json::Object(map));
        }
        loop {
            self.skip_ws();
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(format!("expected `:` at offset {}", self.pos));
            }
            self.pos += 1;
            let val = self.parse_value()?;
            map.insert(key, val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(Json::Object(map));
                }
                _ => return Err(format!("expected `,` or `}}` at offset {}", self.pos)),
            }
        }
    }
}

fn utf8_char_width(first: u8) -> usize {
    if first < 0x80 {
        1
    } else if (first & 0xE0) == 0xC0 {
        2
    } else if (first & 0xF0) == 0xE0 {
        3
    } else {
        4
    }
}

#[cfg(test)]
pub(crate) fn load_repo_policy() -> Policy {
    Policy::load_from(&crate::repo_root().join(POLICY_PATH))
        .expect("governance/policy.json must parse")
}

#[cfg(test)]
pub(crate) fn load_repo_quotas() -> Quotas {
    Quotas::load_from(&crate::repo_root().join(QUOTAS_PATH))
        .expect("governance/quotas.json must parse")
}

#[cfg(test)]
mod tests {
    use super::{load_repo_policy, load_repo_quotas, parse_json, strip_rust_hash};

    #[test]
    fn parses_real_policy_and_quotas_manifests() {
        let policy = load_repo_policy();
        assert!(policy.is_tier1("software/bsp/src/motor/bus_pwm.rs"));
        assert!(policy.is_tier1("governance/policy.json"));
        assert!(policy.is_tier2("software/contracts/src/lib.rs"));
        assert!(policy.is_tier2("governance/quotas.json"));
        assert!(policy.is_oracle("software/foc-fast-core/src/motor/chain_fast/tests.rs"));
        assert!(policy.is_business_code("software/foc-fast-core/src/motor/chain_pid.rs"));
        assert!(!policy.is_business_code("software/foc-fast-core/src/motor/chain_pid/tests.rs"));
        assert!(policy.is_adjudicator_writable("governance/quotas.json"));
        assert!(
            policy.is_adjudicator_writable("software/foc-fast-core/src/motor/chain_pid/tests.rs")
        );
        assert!(!policy.is_adjudicator_writable("software/foc-fast-core/src/motor/chain_pid.rs"));

        let quotas = load_repo_quotas();
        assert_eq!(quotas.isr_stack_limit_bytes, 256);
        assert!(quotas
            .find_symbol("bsp::motor::bus_adc::Adc::take_sample::h78f67de51f7725cf")
            .is_some());
        assert_eq!(
            strip_rust_hash("foc_fast_core::motor::chain_pid::Pi::update::h7e06a17950c5903a"),
            "foc_fast_core::motor::chain_pid::Pi::update"
        );
    }

    #[test]
    fn sandbox_role_file_round_trips_and_env_precedes() {
        use super::{resolve_allow_paths, resolve_role, SandboxRole};
        use std::path::Path;

        let dir = std::env::temp_dir().join(format!("mit-motor-role-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("sandbox-role.json");
        SandboxRole::write_to(
            &path,
            "sandbox-prod",
            &["software/foc-fast-core/src/motor/chain_pid.rs".to_string()],
            "run-42",
        )
        .expect("write role file");

        let disk = SandboxRole::load_from(&path).expect("role file parses");
        assert_eq!(disk.role, "sandbox-prod");
        assert_eq!(disk.allow_paths.len(), 1);
        assert_eq!(disk.run_id, "run-42");

        assert_eq!(resolve_role(None, Some(&disk)), "sandbox-prod");
        assert_eq!(
            resolve_role(Some("adjudicator"), Some(&disk)),
            "adjudicator"
        );
        assert!(resolve_role(Some("  "), Some(&disk)).eq("sandbox-prod"));
        assert_eq!(resolve_role(None, None), "");

        assert_eq!(
            resolve_allow_paths(None, Some(&disk)),
            vec!["software/foc-fast-core/src/motor/chain_pid.rs".to_string()]
        );
        assert_eq!(
            resolve_allow_paths(Some("a\\b, c;d"), Some(&disk)),
            vec!["a/b".to_string(), "c".to_string(), "d".to_string()]
        );

        assert!(
            SandboxRole::load_from(Path::new(&format!("{}-missing", path.display()))).is_none()
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn json_parser_handles_escapes_and_utf8() {
        let j = parse_json(r#"{"msg":"中文 \"ok\"","n":42,"flag":true,"arr":[1,2]}"#)
            .expect("valid json");
        assert_eq!(j.string_field("msg").unwrap(), "中文 \"ok\"");
        assert_eq!(j.u64_field("n").unwrap(), 42);
        assert!(j.bool_field("flag").unwrap());
    }
}
