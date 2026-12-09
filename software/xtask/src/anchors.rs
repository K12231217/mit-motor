//! H8 iron-plate mechanical lock.
//!
//! H8a: every `governance/provenance.json` entry carrying a physical constant must trace to a
//! primary source. H8b: every `anchors/hardware_golden/MANIFEST.json` trace must exist and match
//! its declared SHA-256; `SILICON_VERIFIED` data must carry an ELF digest and board revision.

use std::path::Path;

use crate::elf_audit::sha256_hex;
use crate::policy::{parse_json, Json};
use crate::support::{fail, CheckResult};

const PROVENANCE_PATH: &str = "governance/provenance.json";
const GOLDEN_MANIFEST_PATH: &str = "anchors/hardware_golden/MANIFEST.json";
const GOLDEN_DIR: &str = "anchors/hardware_golden";

const REQUIRED_FIELDS: [&str; 7] = [
    "symbol",
    "code_file",
    "value",
    "unit",
    "source_kind",
    "primary_ref",
    "status",
];
const SOURCE_KINDS: [&str; 4] = ["DATASHEET", "BENCH_MEASURED", "DERIVED", "UNVERIFIED_OPEN"];
const STATUSES: [&str; 2] = ["VERIFIED", "OPEN_BLOCKER"];
const FORBIDDEN_PRIMARY_REF: [&str; 6] = [
    "docs/archive/",
    "handoff.md",
    "todo",
    "tbd",
    "guess",
    "unknown",
];

pub fn check_iron_plates() -> CheckResult {
    let root = crate::repo_root();
    let provenance = std::fs::read_to_string(root.join(PROVENANCE_PATH))
        .map_err(|e| {
            fail(
                format!("H8a 无法读取 {PROVENANCE_PATH}"),
                vec![e.to_string()],
            )
        })
        .and_then(|text| validate_provenance(&root, &text))?;
    let golden = match std::fs::read_to_string(root.join(GOLDEN_MANIFEST_PATH)) {
        Ok(text) => validate_golden_manifest(&root, &text)?,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            "0 条黄金轨迹（MANIFEST 尚未安装）".to_string()
        }
        Err(e) => {
            return Err(fail(
                format!("H8b 无法读取 {GOLDEN_MANIFEST_PATH}"),
                vec![e.to_string()],
            ))
        }
    };
    Ok(format!("H8a {provenance}; H8b {golden}"))
}

fn field<'a>(entry: &'a Json, key: &str) -> &'a str {
    entry
        .get(key)
        .and_then(Json::as_str)
        .map(str::trim)
        .unwrap_or("")
}

fn has_pub_const(src: &str, symbol: &str) -> bool {
    const PREFIX: &str = "pub const ";
    src.match_indices(PREFIX).any(|(idx, _)| {
        src[idx + PREFIX.len()..]
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .eq(symbol.chars())
    })
}

fn validate_provenance(base: &Path, text: &str) -> CheckResult {
    let root = parse_json(text)
        .map_err(|e| fail(format!("H8a {PROVENANCE_PATH} JSON 解析失败"), vec![e]))?;
    let entries = root
        .get("entries")
        .and_then(Json::as_array)
        .ok_or_else(|| {
            fail(
                format!("H8a {PROVENANCE_PATH} 缺少 `entries` 数组"),
                Vec::new(),
            )
        })?;
    if entries.is_empty() {
        return Err(fail(
            format!("H8a {PROVENANCE_PATH} 的 `entries` 为空"),
            Vec::new(),
        ));
    }

    let mut hits = Vec::new();
    let mut verified = 0usize;
    let mut open: Vec<String> = Vec::new();
    for (idx, entry) in entries.iter().enumerate() {
        let symbol = field(entry, "symbol");
        let label = if symbol.is_empty() {
            format!("entry[{idx}]")
        } else {
            symbol.to_string()
        };
        for required in REQUIRED_FIELDS {
            if field(entry, required).is_empty() {
                hits.push(format!("{label}: 字段 `{required}` 缺失或为空"));
            }
        }
        let (source_kind, status, primary_ref) = (
            field(entry, "source_kind"),
            field(entry, "status"),
            field(entry, "primary_ref"),
        );
        if !source_kind.is_empty() && !SOURCE_KINDS.contains(&source_kind) {
            hits.push(format!("{label}: source_kind `{source_kind}` 非法（只允许 DATASHEET|BENCH_MEASURED|DERIVED|UNVERIFIED_OPEN）"));
        }
        if !status.is_empty() && !STATUSES.contains(&status) {
            hits.push(format!(
                "{label}: status `{status}` 非法（只允许 VERIFIED|OPEN_BLOCKER）"
            ));
        }
        if status == "VERIFIED" {
            if source_kind == "UNVERIFIED_OPEN" {
                hits.push(format!(
                    "{label}: UNVERIFIED_OPEN 不得标成 VERIFIED（必须 OPEN_BLOCKER）"
                ));
            }
            let lowered = primary_ref.to_lowercase();
            if let Some(fragment) = FORBIDDEN_PRIMARY_REF.iter().find(|f| lowered.contains(*f)) {
                hits.push(format!("{label}: VERIFIED 条目的 primary_ref 含二手/未决证据 `{fragment}`：{primary_ref}"));
            }
        }
        if source_kind == "UNVERIFIED_OPEN" && status != "OPEN_BLOCKER" {
            hits.push(format!(
                "{label}: source_kind 为 UNVERIFIED_OPEN 时 status 必须是 OPEN_BLOCKER"
            ));
        }
        match status {
            "VERIFIED" => verified += 1,
            "OPEN_BLOCKER" => open.push(label.clone()),
            _ => {}
        }

        let code_file = field(entry, "code_file");
        if code_file.is_empty() {
            continue;
        }
        let code_path = base.join(code_file);
        if !code_path.is_file() {
            hits.push(format!("{label}: code_file `{code_file}` 不存在"));
        } else if entry
            .get("is_rust_const")
            .and_then(Json::as_bool)
            .unwrap_or(true)
            && !symbol.is_empty()
        {
            match std::fs::read_to_string(&code_path) {
                Ok(src) if has_pub_const(&src, symbol) => {}
                Ok(_) => hits.push(format!("{label}: `pub const {symbol}` 未在 {code_file} 中找到（纯注释假设请设 is_rust_const=false）")),
                Err(e) => hits.push(format!("{label}: 无法读取 {code_file}: {e}")),
            }
        }
    }

    if !hits.is_empty() {
        return Err(fail(
            format!(
                "{PROVENANCE_PATH}: {} 条溯源违规（硬件常数必须有可追的一手来源）",
                hits.len()
            ),
            hits,
        ));
    }
    let blockers = if open.is_empty() {
        String::new()
    } else {
        format!(": {}", open.join(", "))
    };
    Ok(format!(
        "{} 个物理常数（{} VERIFIED, {} OPEN_BLOCKER{blockers}）",
        entries.len(),
        verified,
        open.len()
    ))
}

fn is_lower_hex_sha256(s: &str) -> bool {
    s.len() == 64
        && s.bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
}

fn validate_golden_manifest(base: &Path, text: &str) -> CheckResult {
    let root = parse_json(text)
        .map_err(|e| fail(format!("H8b {GOLDEN_MANIFEST_PATH} JSON 解析失败"), vec![e]))?;
    let traces = root.get("traces").and_then(Json::as_array).ok_or_else(|| {
        fail(
            format!("H8b {GOLDEN_MANIFEST_PATH} 缺少 `traces` 数组"),
            Vec::new(),
        )
    })?;

    let mut hits = Vec::new();
    for (idx, trace) in traces.iter().enumerate() {
        let id = field(trace, "id");
        let label = if id.is_empty() {
            format!("trace[{idx}]")
        } else {
            id.to_string()
        };
        for required in ["id", "file", "sha256", "kind", "status"] {
            if field(trace, required).is_empty() {
                hits.push(format!("{label}: 字段 `{required}` 缺失或为空"));
            }
        }
        let (file, declared) = (field(trace, "file"), field(trace, "sha256"));
        if !declared.is_empty() && !is_lower_hex_sha256(declared) {
            hits.push(format!(
                "{label}: sha256 `{declared}` 不是 64 位小写十六进制"
            ));
        }
        if !file.is_empty() {
            let rel_path = Path::new(file);
            if rel_path.is_absolute()
                || rel_path
                    .components()
                    .any(|c| matches!(c, std::path::Component::ParentDir))
            {
                hits.push(format!(
                    "{label}: file `{file}` 必须是 {GOLDEN_DIR}/ 内的相对路径"
                ));
            } else {
                match std::fs::read(base.join(GOLDEN_DIR).join(rel_path)) {
                    Ok(bytes)
                        if is_lower_hex_sha256(declared) && sha256_hex(&bytes) != declared =>
                    {
                        hits.push(format!(
                            "{label}: {GOLDEN_DIR}/{file} SHA-256 不匹配（内容被篡改或声明过期）"
                        ));
                    }
                    Ok(_) => {}
                    Err(_) => {
                        hits.push(format!("{label}: 黄金轨迹文件 {GOLDEN_DIR}/{file} 不存在"))
                    }
                }
            }
        }
        if field(trace, "status") == "SILICON_VERIFIED" {
            for key in ["elf_sha256", "board_rev"] {
                if field(trace, key).is_empty() {
                    hits.push(format!("{label}: SILICON_VERIFIED 必须带非空 {key}（禁止无标签合成数据冒充硅片数据）"));
                }
            }
        }
    }

    if hits.is_empty() {
        Ok(format!("{} 条黄金轨迹（SHA-256 全部匹配）", traces.len()))
    } else {
        Err(fail(
            format!(
                "{GOLDEN_MANIFEST_PATH}: {} 条黄金轨迹完整性违规",
                hits.len()
            ),
            hits,
        ))
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    use super::{validate_golden_manifest, validate_provenance, GOLDEN_DIR};
    use crate::elf_audit::sha256_hex;

    static SEQ: AtomicU64 = AtomicU64::new(0);
    const CODE: &str = "code/consts.rs";

    struct TempRepo(PathBuf);

    impl TempRepo {
        fn new() -> Self {
            let seq = SEQ.fetch_add(1, Ordering::Relaxed);
            let path =
                std::env::temp_dir().join(format!("xtask-anchors-{}-{seq}", std::process::id()));
            std::fs::create_dir_all(&path).expect("create temp repo");
            Self(path)
        }

        fn write(&self, rel: &str, body: impl AsRef<[u8]>) {
            let path = self.0.join(rel);
            std::fs::create_dir_all(path.parent().expect("parent")).expect("create parent");
            std::fs::write(path, body).expect("write fixture");
        }
    }

    impl Drop for TempRepo {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    fn entry(
        symbol: &str,
        code_file: &str,
        source_kind: &str,
        status: &str,
        primary_ref: &str,
    ) -> String {
        format!(
            r#"{{"symbol":"{symbol}","code_file":"{code_file}","value":"1","unit":"u","source_kind":"{source_kind}","primary_ref":"{primary_ref}","status":"{status}"}}"#
        )
    }

    fn provenance(entries: &[String]) -> String {
        format!(r#"{{"version":1,"entries":[{}]}}"#, entries.join(","))
    }

    fn golden(traces: &[String]) -> String {
        format!(r#"{{"version":1,"traces":[{}]}}"#, traces.join(","))
    }

    fn trace(id: &str, file: &str, sha256: &str) -> String {
        format!(
            r#"{{"id":"{id}","file":"{file}","sha256":"{sha256}","kind":"STEP","status":"SYNTHETIC"}}"#
        )
    }

    fn assert_hit(hits: &[String], needle: &str) {
        assert!(
            hits.iter().any(|h| h.contains(needle)),
            "missing `{needle}` in {hits:?}"
        );
    }

    #[test]
    fn provenance_accepts_verified_datasheet_and_counts_open_blockers() {
        let repo = TempRepo::new();
        repo.write(CODE, "pub const D_MAX: f32 = 0.8;\n");
        let text = provenance(&[
            entry("D_MAX", CODE, "DERIVED", "VERIFIED", "1 - 5 us / 25 us"),
            format!(
                r#"{{"symbol":"LOW_SIDE_T_SET_NS","code_file":"{CODE}","value":"2000","unit":"ns","source_kind":"UNVERIFIED_OPEN","primary_ref":"requires E3","status":"OPEN_BLOCKER","is_rust_const":false}}"#
            ),
        ]);
        let summary = validate_provenance(&repo.0, &text).expect("valid registry");
        assert!(summary.contains("2 个物理常数"));
        assert!(summary.contains("1 VERIFIED, 1 OPEN_BLOCKER: LOW_SIDE_T_SET_NS"));
    }

    #[test]
    fn provenance_rejects_archive_path_as_verified_primary_source() {
        let repo = TempRepo::new();
        repo.write(CODE, "pub const D_MAX: f32 = 0.8;\n");
        let text = provenance(&[entry(
            "D_MAX",
            CODE,
            "DATASHEET",
            "VERIFIED",
            "docs/archive/hardware-facts.md 2.3",
        )]);
        assert_hit(
            &validate_provenance(&repo.0, &text)
                .expect_err("archive ref must fail")
                .1,
            "二手/未决证据",
        );
    }

    #[test]
    fn provenance_rejects_unverified_open_marked_verified() {
        let repo = TempRepo::new();
        repo.write(CODE, "pub const D_MAX: f32 = 0.8;\n");
        let text = provenance(&[entry(
            "D_MAX",
            CODE,
            "UNVERIFIED_OPEN",
            "VERIFIED",
            "requires E3",
        )]);
        assert_hit(
            &validate_provenance(&repo.0, &text)
                .expect_err("must fail")
                .1,
            "UNVERIFIED_OPEN 不得标成 VERIFIED",
        );
    }

    #[test]
    fn provenance_requires_pub_const_unless_comment_assumption() {
        let repo = TempRepo::new();
        repo.write(CODE, "pub const OTHER: f32 = 1.0;\n");
        let text = provenance(&[entry("D_MAX", CODE, "DERIVED", "VERIFIED", "formula")]);
        assert_hit(
            &validate_provenance(&repo.0, &text)
                .expect_err("missing const")
                .1,
            "pub const D_MAX",
        );

        let text = provenance(&[format!(
            r#"{{"symbol":"LOW_SIDE_T_SET_NS","code_file":"{CODE}","value":"2000","unit":"ns","source_kind":"UNVERIFIED_OPEN","primary_ref":"requires E3","status":"OPEN_BLOCKER","is_rust_const":false}}"#
        )]);
        assert!(validate_provenance(&repo.0, &text)
            .expect("comment assumption")
            .contains("OPEN_BLOCKER"));
    }

    #[test]
    fn provenance_rejects_missing_code_file() {
        let repo = TempRepo::new();
        let text = provenance(&[entry(
            "D_MAX",
            "code/missing.rs",
            "DERIVED",
            "VERIFIED",
            "formula",
        )]);
        assert_hit(
            &validate_provenance(&repo.0, &text)
                .expect_err("missing file")
                .1,
            "不存在",
        );
    }

    #[test]
    fn golden_manifest_accepts_matching_sha256() {
        let repo = TempRepo::new();
        let body = b"time,speed\n0,1\n";
        repo.write(&format!("{GOLDEN_DIR}/step.csv"), body);
        let text = golden(&[trace("step", "step.csv", &sha256_hex(body))]);
        assert!(validate_golden_manifest(&repo.0, &text)
            .expect("valid trace")
            .contains("1 条黄金轨迹"));
    }

    #[test]
    fn golden_manifest_fails_on_one_byte_tamper_or_missing_file() {
        let repo = TempRepo::new();
        let body = b"time,speed\n0,1\n";
        let declared = sha256_hex(body);
        repo.write(&format!("{GOLDEN_DIR}/step.csv"), b"time,speed\n0,2\n");
        let text = golden(&[trace("step", "step.csv", &declared)]);
        assert_hit(
            &validate_golden_manifest(&repo.0, &text)
                .expect_err("tamper")
                .1,
            "SHA-256 不匹配",
        );
        let text = golden(&[trace("step", "absent.csv", &sha256_hex(b"x"))]);
        assert_hit(
            &validate_golden_manifest(&repo.0, &text)
                .expect_err("missing")
                .1,
            "不存在",
        );
    }

    #[test]
    fn golden_manifest_silicon_verified_requires_elf_and_board_rev() {
        let repo = TempRepo::new();
        let body = b"data";
        repo.write(&format!("{GOLDEN_DIR}/step.csv"), body);
        let text = format!(
            r#"{{"version":1,"traces":[{{"id":"step","file":"step.csv","sha256":"{}","kind":"STEP","status":"SILICON_VERIFIED"}}]}}"#,
            sha256_hex(body)
        );
        let hits = validate_golden_manifest(&repo.0, &text)
            .expect_err("unlabeled")
            .1;
        assert_hit(&hits, "elf_sha256");
        assert_hit(&hits, "board_rev");
    }

    #[test]
    fn golden_manifest_rejects_uppercase_or_short_sha256() {
        let repo = TempRepo::new();
        let body = b"data";
        repo.write(&format!("{GOLDEN_DIR}/step.csv"), body);
        let text = golden(&[trace("step", "step.csv", &sha256_hex(body).to_uppercase())]);
        assert_hit(
            &validate_golden_manifest(&repo.0, &text)
                .expect_err("bad hex")
                .1,
            "64 位小写十六进制",
        );
    }

    #[test]
    fn absolute_and_parent_relative_trace_paths_are_rejected() {
        let repo = TempRepo::new();
        let text = golden(&[trace("step", "../escape.csv", &sha256_hex(b"x"))]);
        assert_hit(
            &validate_golden_manifest(&repo.0, &text)
                .expect_err("escape")
                .1,
            "相对路径",
        );
    }
}
