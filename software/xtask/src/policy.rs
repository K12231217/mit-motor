//! Governance manifests and the zero-dependency JSON parser.

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::path::Path;

pub const POLICY_PATH: &str = "governance/policy.json";
pub const QUOTAS_PATH: &str = "governance/quotas.json";
/// Per-worktree role marker written by `cargo xtask orchestrate`.
pub const SANDBOX_ROLE_PATH: &str = ".scratch/sandbox-role.json";

pub const KNOWN_SANDBOX_ROLES: [&str; 3] = ["sandbox-prod", "sandbox-explore", "sandbox-probe"];

pub fn is_known_sandbox_role(role: &str) -> bool {
    KNOWN_SANDBOX_ROLES.contains(&role)
}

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
        let json = parse_json(&std::fs::read_to_string(path).ok()?).ok()?;
        let role = json.get("role").and_then(Json::as_str)?.trim().to_string();
        if role.is_empty() {
            return None;
        }
        let allow_paths = json
            .get("allow_paths")
            .and_then(Json::as_array)
            .map(|arr| {
                parse_path_list(
                    &arr.iter()
                        .filter_map(Json::as_str)
                        .collect::<Vec<_>>()
                        .join(","),
                )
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

    pub fn write_to(path: &Path, role: &str, allow: &[String], run_id: &str) -> Result<(), String> {
        let body = crate::support::jobject(&[
            ("role", crate::support::jstr(role)),
            (
                "allow_paths",
                crate::support::jarray(
                    &allow
                        .iter()
                        .map(|p| crate::support::jstr(p))
                        .collect::<Vec<_>>(),
                ),
            ),
            ("run_id", crate::support::jstr(run_id)),
        ]);
        crate::support::write_atomic(path, &body)
    }
}

/// Split a comma/semicolon separated allowlist into normalized repo paths.
pub fn parse_path_list(raw: &str) -> Vec<String> {
    raw.split([',', ';'])
        .map(|item| item.trim().replace('\\', "/"))
        .filter(|item| !item.is_empty())
        .collect()
}

/// Environment wins when non-empty; otherwise the on-disk role marker.
pub fn resolve_role(env_role: Option<&str>, disk: Option<&SandboxRole>) -> String {
    env_role
        .map(str::trim)
        .filter(|role| !role.is_empty())
        .map(str::to_string)
        .or_else(|| disk.map(|d| d.role.clone()))
        .unwrap_or_default()
}

pub fn resolve_allow_paths(env_allow: Option<&str>, disk: Option<&SandboxRole>) -> Vec<String> {
    match env_allow.filter(|raw| !raw.trim().is_empty()) {
        Some(raw) => parse_path_list(raw),
        None => disk.map(|d| d.allow_paths.clone()).unwrap_or_default(),
    }
}

pub fn runtime_role() -> String {
    let env = std::env::var("MIT_MOTOR_ROLE").ok();
    resolve_role(env.as_deref(), SandboxRole::load_default().as_ref())
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Policy {
    pub tier1_frozen_paths: Vec<String>,
    pub tier2_locked_paths: Vec<String>,
    pub oracle_suffixes: Vec<String>,
    pub adjudicator_writable_paths: Vec<String>,
    pub business_code_prefixes: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SymbolQuota {
    pub prefix: String,
    pub max_bytes: Option<u64>,
    pub max_insns: Option<usize>,
    pub max_stack_bytes: Option<u64>,
}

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
        Self::parse(&crate::support::read_str(path)?)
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
        Self::parse(&crate::support::read_str(path)?)
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let root = parse_json(text)?;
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
        let symbols = root
            .get("symbols")
            .and_then(Json::as_array)
            .unwrap_or_default()
            .iter()
            .map(|entry| {
                Ok(SymbolQuota {
                    prefix: entry.string_field("prefix")?,
                    max_bytes: entry.get("max_bytes").and_then(Json::as_u64),
                    max_insns: entry
                        .get("max_insns")
                        .and_then(Json::as_u64)
                        .map(|n| n as usize),
                    max_stack_bytes: entry.get("max_stack_bytes").and_then(Json::as_u64),
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok(Self {
            isr_stack_limit_bytes: root.u64_field("isr_stack_limit_bytes")?,
            crate_stack_limit_bytes,
            symbols,
        })
    }

    /// Match a demangled symbol against configured prefix quotas.
    pub fn find_symbol(&self, demangled: &str) -> Option<&SymbolQuota> {
        let normalized = normalize_demangled_symbol(demangled);
        self.symbols
            .iter()
            .find(|q| normalized.as_ref() == q.prefix.as_str())
    }
}

/// Canonical quota name for both legacy and Rust v0 demangler output. Strips the legacy
/// `::h<16 hex>` hash, then rewrites v0 inherent methods `<path::Type>::method` to
/// `path::Type::method`. Trait impls `<T as Trait>::method` stay as-is because their ` as ` marker
/// means the prefix is not an inherent type path.
pub fn normalize_demangled_symbol(sym: &str) -> Cow<'_, str> {
    let sym = strip_rust_hash(sym);
    if !sym.starts_with('<') {
        return Cow::Borrowed(sym);
    }
    let mut depth = 0usize;
    let mut close = None;
    let mut prev = '\0';
    for (idx, ch) in sym.char_indices() {
        match ch {
            '<' => depth += 1,
            '>' if prev != '-' => {
                depth = depth.saturating_sub(1);
                if depth == 0 {
                    close = Some(idx);
                    break;
                }
            }
            _ => {}
        }
        prev = ch;
    }
    let Some(close) = close else {
        return Cow::Borrowed(sym);
    };
    let Some(method) = sym[close + 1..].strip_prefix("::") else {
        return Cow::Borrowed(sym);
    };
    let self_type = &sym[1..close];
    if self_type.contains(" as ") {
        return Cow::Borrowed(sym);
    }
    Cow::Owned(format!("{self_type}::{method}"))
}

/// Strip the trailing Rust disambiguator (`::h<16 hex>`).
pub fn strip_rust_hash(sym: &str) -> &str {
    if let Some((head, tail)) = sym.rsplit_once("::h") {
        if tail.len() == 16 && tail.chars().all(|c| c.is_ascii_hexdigit()) {
            return head;
        }
    }
    sym
}

/// Match a repo-relative path against a directory prefix or an exact file.
pub fn matches_path(path: &str, entry: &str) -> bool {
    let (path, entry) = (
        path.trim_start_matches("./"),
        entry.trim_start_matches("./"),
    );
    if entry.ends_with('/') {
        return path.starts_with(entry);
    }
    path == entry
        || path
            .strip_prefix(entry)
            .is_some_and(|rest| rest.starts_with('/'))
}

pub fn matches_any(path: &str, entries: &[String]) -> bool {
    entries.iter().any(|entry| matches_path(path, entry))
}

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
    pub fn as_object(&self) -> Option<&BTreeMap<String, Json>> {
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
            Json::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_u64(&self) -> Option<u64> {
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
        self.get(key)
            .and_then(Json::as_array)
            .ok_or_else(|| format!("missing or invalid array field `{key}`"))?
            .iter()
            .map(|item| {
                item.as_str()
                    .map(str::to_string)
                    .ok_or_else(|| format!("non-string element in `{key}`"))
            })
            .collect()
    }
}

pub fn parse_json(text: &str) -> Result<Json, String> {
    let mut parser = Parser {
        bytes: text.as_bytes(),
        pos: 0,
    };
    let val = parser.value()?;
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

    fn value(&mut self) -> Result<Json, String> {
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.object(),
            Some(b'[') => self.array(),
            Some(b'"') => self.string().map(Json::Str),
            Some(b't') => self.literal(b"true").map(|()| Json::Bool(true)),
            Some(b'f') => self.literal(b"false").map(|()| Json::Bool(false)),
            Some(b'n') => self.literal(b"null").map(|()| Json::Null),
            Some(b'-' | b'0'..=b'9') => self.number(),
            Some(other) => Err(format!(
                "unexpected JSON byte `{}` at offset {}",
                other as char, self.pos
            )),
            None => Err("unexpected EOF in JSON".to_string()),
        }
    }

    fn literal(&mut self, lit: &[u8]) -> Result<(), String> {
        if !self.bytes[self.pos..].starts_with(lit) {
            return Err(format!("invalid JSON literal at offset {}", self.pos));
        }
        self.pos += lit.len();
        Ok(())
    }

    fn string(&mut self) -> Result<String, String> {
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
                    let esc = *self
                        .bytes
                        .get(self.pos)
                        .ok_or_else(|| "unterminated JSON escape".to_string())?;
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
                        b'u' => out.push(self.unicode_escape()?),
                        other => return Err(format!("unknown JSON escape `\\{}`", other as char)),
                    }
                }
                _ => {
                    let start = self.pos - 1;
                    let width = utf8_width(b);
                    let slice = self
                        .bytes
                        .get(start..start + width)
                        .ok_or_else(|| "truncated UTF-8 in JSON string".to_string())?;
                    out.push_str(
                        std::str::from_utf8(slice)
                            .map_err(|e| format!("invalid UTF-8 in JSON string: {e}"))?,
                    );
                    self.pos = start + width;
                }
            }
        }
        Err("unterminated JSON string".to_string())
    }

    fn unicode_escape(&mut self) -> Result<char, String> {
        let hex = self
            .bytes
            .get(self.pos..self.pos + 4)
            .ok_or_else(|| "truncated \\u escape in JSON".to_string())?;
        let text = std::str::from_utf8(hex).map_err(|e| format!("invalid \\u escape: {e}"))?;
        let code =
            u32::from_str_radix(text, 16).map_err(|e| format!("invalid \\u hex `{text}`: {e}"))?;
        self.pos += 4;
        char::from_u32(code).ok_or_else(|| format!("invalid \\u code point 0x{code:x}"))
    }

    fn number(&mut self) -> Result<Json, String> {
        let start = self.pos;
        while self
            .peek()
            .is_some_and(|b| matches!(b, b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9'))
        {
            self.pos += 1;
        }
        let raw = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|e| format!("invalid number UTF-8: {e}"))?;
        raw.parse::<f64>()
            .map(Json::Number)
            .map_err(|e| format!("invalid JSON number `{raw}`: {e}"))
    }

    fn array(&mut self) -> Result<Json, String> {
        self.pos += 1;
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(Json::Array(items));
        }
        loop {
            items.push(self.value()?);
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

    fn object(&mut self) -> Result<Json, String> {
        self.pos += 1;
        let mut map = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(Json::Object(map));
        }
        loop {
            self.skip_ws();
            let key = self.string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(format!("expected `:` at offset {}", self.pos));
            }
            self.pos += 1;
            map.insert(key, self.value()?);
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

fn utf8_width(first: u8) -> usize {
    match first {
        0x00..=0x7F => 1,
        0xC0..=0xDF => 2,
        0xE0..=0xEF => 3,
        _ => 4,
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
    use super::{
        load_repo_policy, load_repo_quotas, normalize_demangled_symbol, parse_json,
        parse_path_list, resolve_allow_paths, resolve_role, strip_rust_hash, SandboxRole,
    };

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
    fn normalize_handles_v0_and_legacy_inherent_methods() {
        assert_eq!(
            normalize_demangled_symbol("<bsp::motor::bus_adc::Adc>::take_sample").as_ref(),
            "bsp::motor::bus_adc::Adc::take_sample"
        );
        assert_eq!(
            normalize_demangled_symbol(
                "<algorithms::motor::service_gate::GainGate>::step::h0123456789abcdef"
            )
            .as_ref(),
            "algorithms::motor::service_gate::GainGate::step"
        );
        assert_eq!(
            normalize_demangled_symbol("<T as Trait>::method").as_ref(),
            "<T as Trait>::method",
            "trait impl paths must not be flattened into an inherent type path"
        );
        assert_eq!(
            normalize_demangled_symbol(
                "foc_fast_core::motor::chain_pid::Pi::update::h7e06a17950c5903a"
            )
            .as_ref(),
            "foc_fast_core::motor::chain_pid::Pi::update"
        );

        let quotas = load_repo_quotas();
        assert!(quotas
            .find_symbol("<bsp::motor::bus_adc::Adc>::take_sample")
            .is_some());
        assert!(quotas
            .find_symbol("<algorithms::motor::service_gate::GainGate>::step")
            .is_some());
        assert!(quotas
            .find_symbol("<algorithms::motor::service_gate::gain::GainGate>::step")
            .is_none());
    }

    #[test]
    fn sandbox_role_file_round_trips_and_env_precedes() {
        let dir = std::env::temp_dir().join(format!("mit-motor-role-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("sandbox-role.json");
        let allow = vec!["software/foc-fast-core/src/motor/chain_pid.rs".to_string()];
        SandboxRole::write_to(&path, "sandbox-prod", &allow, "run-42").expect("write role file");

        let disk = SandboxRole::load_from(&path).expect("role file parses");
        assert_eq!(
            (&disk.role[..], disk.allow_paths.len(), &disk.run_id[..]),
            ("sandbox-prod", 1, "run-42")
        );
        assert_eq!(resolve_role(None, Some(&disk)), "sandbox-prod");
        assert_eq!(
            resolve_role(Some("adjudicator"), Some(&disk)),
            "adjudicator"
        );
        assert_eq!(resolve_role(Some("  "), Some(&disk)), "sandbox-prod");
        assert_eq!(resolve_role(None, None), "");
        assert_eq!(resolve_allow_paths(None, Some(&disk)), allow);
        assert_eq!(
            resolve_allow_paths(Some("a\\b, c;d"), Some(&disk)),
            vec!["a/b", "c", "d"]
        );
        assert!(SandboxRole::load_from(&path.with_extension("missing")).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn json_parser_handles_escapes_and_utf8() {
        let j = parse_json(r#"{"msg":"中文 \"ok\"","n":42,"flag":true,"arr":[1,2]}"#)
            .expect("valid json");
        assert_eq!(j.string_field("msg").unwrap(), "中文 \"ok\"");
        assert_eq!(j.u64_field("n").unwrap(), 42);
        assert!(j.bool_field("flag").unwrap());
        assert_eq!(
            j.string_list("arr").unwrap_err(),
            "non-string element in `arr`"
        );
        assert!(parse_json("{\"a\":1} x").is_err());
        assert_eq!(parse_path_list(" a\\b ,, c "), vec!["a/b", "c"]);
    }
}
