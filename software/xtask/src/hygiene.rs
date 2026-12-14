//! Collaboration hygiene: H2 / H4 / H5 / H6 / H7 / H8.
//!
//! Scans the three shipped source trees (`xtask` itself is excluded: checker literals would
//! self-match). Comment parsing is line-level; any hit is FAIL, never a warning.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use crate::fs::{collect_rs, rel};
use crate::support::{fail, read, report, CheckResult};

const COMMENT_EXTRA_ROOTS: [&str; 2] = ["software/sim-replay/src", "software/sim-replay/tests"];
const ARCH_DOC: &str = "docs/software-architecture.md";
const REGISTRY_START: &str = "<!-- module-registry:start -->";
const REGISTRY_END: &str = "<!-- module-registry:end -->";
const LAYERS: [&str; 4] = ["app", "dev", "bsp", "lib"];
const DOMAINS: [&str; 4] = ["joint", "motor", "rc", "imu"];
const ROLES: [&str; 6] = ["task", "service", "protocol", "bus", "config", "chain"];
const OWNED_MARKERS: [&str; 2] = ["TODO", "FIXME"];
const FORBIDDEN_MARKERS: [&str; 2] = ["XXX", "HACK"];
const FORBIDDEN_COMMENT_PHRASES: [&str; 60] = [
    "旧实现",
    "旧版本",
    "旧方案",
    "旧口径",
    "旧逻辑",
    "旧代码",
    "新方案",
    "本次修复",
    "此次修复",
    "本轮修复",
    "本次改动",
    "改成了",
    "之前是",
    "以前是",
    "原来是",
    "曾用",
    "曾经",
    "不再像",
    "而不是像",
    "为修复",
    "为了修复",
    "打补丁",
    "临时补丁",
    "避免死锁",
    "修掉",
    "修好",
    "历史原因",
    "历史遗留",
    "背景知识",
    "需要注意的是",
    "值得注意",
    "综上所述",
    "总而言之",
    "换句话说",
    "也就是说",
    "事实上",
    "正如前面",
    "如前所述",
    "这里之所以",
    "原因在于",
    "P0-",
    "P1-",
    "P2-",
    "Fix A",
    "Fix B",
    "Fix C",
    "Fix D",
    "Fix E",
    "Round 1",
    "Round 2",
    "Round 3",
    "Step 1",
    "Step 2",
    "old implementation",
    "previous implementation",
    "previously",
    "used to be",
    "workaround for",
    "quick fix",
    "band-aid",
];
const MAX_INLINE_COMMENT_LINES: usize = 5;
const MAX_ITEM_DOC_PROSE_LINES: usize = 10;
const MAX_MODULE_DOC_PROSE_LINES: usize = 14;

const IGNORED_DOC_DIRS: [&str; 10] = [
    ".git",
    ".idea",
    ".vscode",
    ".embeddedskills",
    "docs/archive",
    "docs/paper",
    "docs/ref",
    "docs/DS_stm32g474rb",
    "hardware",
    "target",
];
const GITIGNORED_DOC_TARGETS: [&str; 2] = ["docs/ref", "docs/DS_stm32g474rb"];
const REQUIRED_AGENTS_REFS: [&str; 5] = [
    "docs/FOC_CONTRACT.md",
    "docs/INDEX.md",
    ".scratch/handoff.md",
    ".agents/skills/mit-motor-governance/SKILL.md",
    "governance/policy.json",
];
const FIRMWARE_CARGO: &str = "software/firmware/Cargo.toml";

pub fn run() -> Result<(), String> {
    report(
        "hygiene",
        "H2/H4/H5/H6/H7/H8",
        &[
            ("H2", check_todo_ownership()),
            ("H5", check_comment_markers()),
            ("H4", check_module_docs()),
            ("H6", check_module_registry()),
            ("H7", check_control_docs()),
            ("H8", crate::anchors::check_iron_plates()),
        ],
    )
}

fn rust_files() -> Result<Vec<PathBuf>, (String, Vec<String>)> {
    let mut files = Vec::new();
    for root in crate::fs::FIRMWARE_SRC_ROOTS {
        collect_rs(Path::new(root), &mut files)
            .map_err(|e| fail(format!("无法扫描 {root}"), vec![e.to_string()]))?;
    }
    files.sort();
    Ok(files)
}

fn locate(path: &str, idx: usize, line: &str, why: &str) -> String {
    format!("{path}:{}: {why}\n            {}", idx + 1, line.trim())
}

/// H2: `TODO(owner, trigger): ...` only; `XXX` / `HACK` are forbidden outright.
fn check_todo_ownership() -> CheckResult {
    let files = rust_files()?;
    let mut hits = Vec::new();
    for file in &files {
        let path = rel(file);
        let src = read(file)?;
        for (idx, raw) in src.lines().enumerate() {
            let Some(comment) = comment_text(raw) else {
                continue;
            };
            for marker in FORBIDDEN_MARKERS {
                if comment.contains(marker) {
                    hits.push(locate(&path, idx, raw, &format!("{marker} 无条件禁止")));
                }
            }
            for marker in OWNED_MARKERS {
                for (offset, _) in comment.match_indices(marker) {
                    if !owned_form(&comment[offset + marker.len()..]) {
                        hits.push(locate(
                            &path,
                            idx,
                            raw,
                            &format!("{marker} 必须写成 {marker}(owner, trigger): 说明"),
                        ));
                    }
                }
            }
        }
    }
    if hits.is_empty() {
        Ok(format!(
            "{} 个文件：TODO/FIXME 均带 owner 与触发条件",
            files.len()
        ))
    } else {
        Err(fail("以下标记没有责任人、触发条件或本身被禁：", hits))
    }
}

/// H5: only `//`, `///`, `//!`; no history/patch prose, separators, or prose walls.
fn check_comment_markers() -> CheckResult {
    let mut files = rust_files()?;
    for root in COMMENT_EXTRA_ROOTS {
        if Path::new(root).exists() {
            collect_rs(Path::new(root), &mut files)
                .map_err(|e| fail(format!("无法扫描 {root}"), vec![e.to_string()]))?;
        }
    }
    files.sort();
    files.dedup();
    let mut hits = Vec::new();
    for file in &files {
        scan_comment_source(&rel(file), &read(file)?, &mut hits);
    }
    if hits.is_empty() {
        Ok(format!(
            "{} 个文件：注释无块注释/分隔线/补丁历史辩词，且无超长散文墙",
            files.len()
        ))
    } else {
        Err(fail("以下注释违反注释结构与精简门禁：", hits))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CommentKind {
    ModuleDoc,
    ItemDoc,
    Inline,
}

fn classify(trimmed: &str) -> Option<(CommentKind, &str)> {
    if let Some(rest) = trimmed.strip_prefix("//!") {
        Some((CommentKind::ModuleDoc, rest.trim()))
    } else if let Some(rest) = trimmed.strip_prefix("///") {
        Some((CommentKind::ItemDoc, rest.trim()))
    } else {
        trimmed
            .strip_prefix("//")
            .map(|rest| (CommentKind::Inline, rest.trim()))
    }
}

fn is_structured_doc_line(text: &str) -> bool {
    text.is_empty()
        || text.starts_with('#')
        || text.starts_with("- ")
        || text.starts_with("* ")
        || text.contains('|')
        || text.contains("──")
        || text
            .split_once(". ")
            .is_some_and(|(num, _)| !num.is_empty() && num.bytes().all(|b| b.is_ascii_digit()))
}

struct Block<'a> {
    kind: CommentKind,
    start: usize,
    first: &'a str,
    raw: usize,
    prose: usize,
    fence: bool,
}

impl Block<'_> {
    fn flush(self, path: &str, hits: &mut Vec<String>) {
        let (limit, what) = match self.kind {
            CommentKind::Inline => (
                MAX_INLINE_COMMENT_LINES,
                format!("连续 `//` 注释 {} 行", self.raw),
            ),
            CommentKind::ItemDoc => (
                MAX_ITEM_DOC_PROSE_LINES,
                format!("`///` 纯散文 {} 行", self.prose),
            ),
            CommentKind::ModuleDoc => (
                MAX_MODULE_DOC_PROSE_LINES,
                format!("`//!` 纯散文 {} 行", self.prose),
            ),
        };
        let measured = match self.kind {
            CommentKind::Inline => self.raw,
            _ => self.prose,
        };
        if measured > limit {
            hits.push(locate(
                path,
                self.start,
                self.first,
                &format!("{what} > {limit} 行（注释只写当前物理模型与契约，改由代码结构自解释）"),
            ));
        }
    }
}

fn scan_comment_source(path: &str, src: &str, hits: &mut Vec<String>) {
    let mut active: Option<Block<'_>> = None;
    for (idx, raw) in src.lines().enumerate() {
        let trimmed = raw.trim_start();
        if trimmed.starts_with("/*") {
            hits.push(locate(path, idx, raw, "块注释：只允许 // / /// / //!"));
        }
        if let Some(comment) = comment_text(raw) {
            let text = comment.trim();
            if text.starts_with("SAFETY") && !path.starts_with("software/bsp/src/") {
                hits.push(locate(
                    path,
                    idx,
                    raw,
                    "// SAFETY: 仅限 software/bsp/src/**（其余 crate 靠 forbid(unsafe_code) 拦截）",
                ));
            }
            if is_separator(text) {
                hits.push(locate(path, idx, raw, "ASCII 分隔线（comment-style §7）"));
            }
            if text.contains("user::") {
                hits.push(locate(
                    path,
                    idx,
                    raw,
                    "旧 crate 名 `user::`：已改名 contracts / algorithms",
                ));
            }
            if let Some(phrase) = FORBIDDEN_COMMENT_PHRASES.iter().find(|p| text.contains(*p)) {
                hits.push(locate(
                    path,
                    idx,
                    raw,
                    &format!("禁止历史/补丁辩词注释 `{phrase}`（注释只写当前物理模型与契约）"),
                ));
            }
        }
        match classify(trimmed) {
            Some((kind, body)) => {
                let fence = body.starts_with("```");
                match active.take() {
                    Some(mut block) if block.kind == kind => {
                        block.raw += 1;
                        block.prose +=
                            usize::from(!block.fence && !fence && !is_structured_doc_line(body));
                        block.fence ^= fence;
                        active = Some(block);
                    }
                    Some(block) => {
                        block.flush(path, hits);
                        active = Some(Block {
                            kind,
                            start: idx,
                            first: raw,
                            raw: 1,
                            prose: usize::from(!fence && !is_structured_doc_line(body)),
                            fence,
                        });
                    }
                    None => {
                        active = Some(Block {
                            kind,
                            start: idx,
                            first: raw,
                            raw: 1,
                            prose: usize::from(!fence && !is_structured_doc_line(body)),
                            fence,
                        });
                    }
                }
            }
            None => {
                if let Some(block) = active.take() {
                    block.flush(path, hits);
                }
            }
        }
    }
    if let Some(block) = active {
        block.flush(path, hits);
    }
}

/// H4: every module file appears in its crate's file tree in the single architecture doc.
fn check_module_docs() -> CheckResult {
    let doc = read(Path::new(ARCH_DOC))?;
    let files = rust_files()?;
    let mut dirs: Vec<String> = files
        .iter()
        .filter_map(|file| {
            rel(file)
                .split_once("/src/")
                .map(|(dir, _)| dir.to_string())
        })
        .collect();
    dirs.sort();
    dirs.dedup();
    let sections = crate_sections(&doc, &dirs);

    let mut hits = Vec::new();
    let mut scanned = 0usize;
    for file in &files {
        let path = rel(file);
        let Some((dir, rest)) = path.split_once("/src/") else {
            hits.push(format!("{path}：不在 <crate>/src/ 下，无法归属文件树"));
            continue;
        };
        let needle = format!("src/{rest}");
        scanned += 1;
        match sections.iter().find(|(name, _)| name == dir) {
            Some((_, body)) if body.contains(&needle) => {}
            Some(_) => hits.push(format!(
                "{path}：{ARCH_DOC} 的 `{dir}/` 块缺 `{needle}`（新文件先写进文件架构）"
            )),
            None => hits.push(format!("{path}：{ARCH_DOC} 没有 `{dir}/` 文件树块")),
        }
    }
    if hits.is_empty() {
        Ok(format!("{scanned} 个模块文件都能在 {ARCH_DOC} 找到"))
    } else {
        Err(fail("以下模块没有写进文件架构：", hits))
    }
}

struct ModuleRow {
    id: String,
    path: String,
    owner: String,
    state: String,
    contract: String,
}

/// H6: each source file belongs to exactly one module; IDs unique and four-axis legal.
fn check_module_registry() -> CheckResult {
    let doc = read(Path::new(ARCH_DOC))?;
    let rows = parse_module_registry(&doc)?;
    let files = rust_files()?;
    let autobins_off = autobins_disabled(&read(Path::new(FIRMWARE_CARGO))?);
    let mut hits = Vec::new();
    let mut ids = BTreeSet::new();

    for row in &rows {
        if !valid_module_id(&row.id) {
            hits.push(format!(
                "{}：模块 ID 必须是 <layer>.<domain>.<role>[_<qualifier>]（四轴闭集）",
                row.id
            ));
        }
        if !ids.insert(row.id.clone()) {
            hits.push(format!("{}：模块 ID 重复", row.id));
        }
        if !valid_owner(&row.owner) {
            hits.push(format!(
                "{}：owner 必须是一个写者（不要逗号、加号、and）",
                row.id
            ));
        }
        if row.contract.trim().is_empty() {
            hits.push(format!("{}：contract 为空", row.id));
        }
        if !Path::new(&row.path).exists() {
            hits.push(format!("{}：path 不存在：{}", row.id, row.path));
        } else {
            match todo_state(&row.path) {
                Ok(has_todo) => match (row.state.as_str(), has_todo) {
                    ("impl", true) => hits.push(format!(
                        "{}：标 `impl` 但 {} 里仍有 `todo!()`",
                        row.id, row.path
                    )),
                    ("scaffold", false) => hits.push(format!(
                        "{}：标 `scaffold` 但 {} 里没有 `todo!()`",
                        row.id, row.path
                    )),
                    ("impl" | "scaffold", _) => {}
                    (other, _) => hits.push(format!(
                        "{}：state 只能是 `impl` 或 `scaffold`（当前 `{other}`）",
                        row.id
                    )),
                },
                Err(e) => hits.push(format!("{}：无法扫描 {}：{e}", row.id, row.path)),
            }
        }
        if !path_matches_id(&row.path, &row.id, autobins_off) {
            hits.push(format!(
                "{}：path 必须按 ID 放在 <crate>/src/<domain>/<role>[_<qualifier>]：{}",
                row.id, row.path
            ));
        }
    }

    let mut scanned = 0usize;
    for file in &files {
        let path = rel(file);
        if is_module_tree_file(&path) {
            continue;
        }
        scanned += 1;
        match covering_rows(&path, &rows).as_slice() {
            [_] => {}
            [] => hits.push(format!(
                "{path}：没有模块注册项（{ARCH_DOC} 的 module-registry 表）"
            )),
            [a, b, ..] => hits.push(format!(
                "{path}：被 {} 与 {} 同时覆盖（一个文件只能属于一个模块）",
                a.id, b.id
            )),
        }
    }

    if hits.is_empty() {
        let scaffolds = rows.iter().filter(|row| row.state == "scaffold").count();
        Ok(format!(
            "{} 个模块 / {scanned} 个文件，ID/owner/state 一致（scaffold {scaffolds} 个）",
            rows.len()
        ))
    } else {
        Err(fail("模块注册表不成立：", hits))
    }
}

fn parse_module_registry(doc: &str) -> Result<Vec<ModuleRow>, (String, Vec<String>)> {
    let start = doc.find(REGISTRY_START).ok_or_else(|| {
        fail(
            format!("{ARCH_DOC} 缺 {REGISTRY_START}"),
            vec!["模块注册表必须带 start/end 标记".to_string()],
        )
    })?;
    let rest = &doc[start + REGISTRY_START.len()..];
    let end = rest.find(REGISTRY_END).ok_or_else(|| {
        fail(
            format!("{ARCH_DOC} 缺 {REGISTRY_END}"),
            vec!["模块注册表必须带 start/end 标记".to_string()],
        )
    })?;

    let mut rows = Vec::new();
    let mut hits = Vec::new();
    for (idx, raw) in rest[..end].lines().enumerate() {
        let line = raw.trim();
        if !line.starts_with('|') || line.starts_with("|---") || line.contains("module id") {
            continue;
        }
        let cells: Vec<&str> = line.trim_matches('|').split('|').map(strip_ticks).collect();
        if cells.len() != 5 {
            hits.push(format!("注册表第 {} 行：需要 5 列", idx + 1));
            continue;
        }
        rows.push(ModuleRow {
            id: cells[0].to_string(),
            path: cells[1].to_string(),
            owner: cells[2].to_string(),
            state: cells[3].to_string(),
            contract: cells[4].to_string(),
        });
    }
    if !hits.is_empty() {
        return Err(fail("模块注册表格式错误：", hits));
    }
    if rows.is_empty() {
        return Err(fail(
            "模块注册表为空",
            vec!["在 start/end 之间至少登记一个模块".to_string()],
        ));
    }
    Ok(rows)
}

/// True when the registry path (file or directory) holds a real `todo!()` (not a doc mention).
fn todo_state(path: &str) -> std::io::Result<bool> {
    let root = Path::new(path);
    let mut files = Vec::new();
    if root.is_dir() {
        collect_rs(root, &mut files)?;
    } else {
        files.push(root.to_path_buf());
    }
    for file in files {
        for line in std::fs::read_to_string(&file)?.lines() {
            if crate::fs::code_only(line).contains("todo!(") {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

fn strip_ticks(s: &str) -> &str {
    s.trim().trim_matches('`').trim()
}

fn valid_owner(owner: &str) -> bool {
    let owner = owner.trim();
    !owner.is_empty()
        && !owner.contains(" and ")
        && !owner
            .chars()
            .any(|c| matches!(c, ',' | '+' | '&' | '/' | '、' | '，'))
}

fn valid_module_id(id: &str) -> bool {
    let parts: Vec<&str> = id.split('.').collect();
    parts.len() == 3
        && LAYERS.contains(&parts[0])
        && DOMAINS.contains(&parts[1])
        && valid_role_qualifier(parts[2])
}

fn valid_role_qualifier(part: &str) -> bool {
    ROLES.iter().any(|role| {
        part == *role
            || part
                .strip_prefix(role)
                .and_then(|rest| rest.strip_prefix('_'))
                .is_some_and(|q| {
                    !q.is_empty()
                        && q.chars()
                            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
                })
    })
}

/// A registry path covers `foo.rs` and `foo/**`. Directory coverage is exact: `foo/mod.rs` never
/// covers the sibling `foo.rs`, because Cargo would build both.
fn path_covered(file: &str, prefix: &str) -> bool {
    match file.strip_prefix(prefix) {
        Some("") | Some(".rs") => true,
        Some(rest) => rest.starts_with('/'),
        None => false,
    }
}

fn registry_path_covers(file: &str, row_path: &str) -> bool {
    if path_covered(file, row_path) {
        return true;
    }
    let Some(dir) = row_path.strip_suffix("/mod.rs") else {
        return false;
    };
    // A mod.rs header owns child modules only: `<name>.rs` and `<name>/main.rs` are separate
    // Cargo binary targets, so they must be registered (and accepted) on their own.
    file.strip_prefix(dir)
        .is_some_and(|rest| rest.starts_with('/') && rest != "/main.rs")
}

fn covering_rows<'a>(file: &str, rows: &'a [ModuleRow]) -> Vec<&'a ModuleRow> {
    rows.iter()
        .filter(|row| registry_path_covers(file, &row.path))
        .collect()
}

fn is_module_tree_file(path: &str) -> bool {
    !path.contains("/src/bin/") && (path.ends_with("/src/lib.rs") || path.ends_with("/mod.rs"))
}

fn path_matches_id(path: &str, id: &str, autobins_off: bool) -> bool {
    let parts: Vec<&str> = id.split('.').collect();
    if parts.len() != 3 || !layer_matches(path, parts[0]) {
        return false;
    }
    if is_module_tree_file(path) {
        return true;
    }
    if path.starts_with("software/firmware/src/bin/") {
        return parts[0] == "app" && bin_path_allowed(path, autobins_off);
    }
    let Some((_, after_src)) = path.split_once("/src/") else {
        return false;
    };
    let suffix = format!("{}/{}", parts[1], parts[2]);
    after_src == suffix
        || after_src == format!("{suffix}.rs")
        || after_src.starts_with(&format!("{suffix}/"))
}

/// Standard Rust `src/bin` layouts. `mod.rs` is the module header; the other file forms need
/// `autobins = false` because Cargo would otherwise auto-discover a second binary and change the
/// ELF under audit. `main.rs` stays the single firmware entry point: any nested `main.rs` is a
/// Cargo bin target, and this workspace has no explicit `[[bin]]` configuration for one.
fn bin_path_allowed(path: &str, autobins_off: bool) -> bool {
    let Some(rest) = path.strip_prefix("software/firmware/src/bin/") else {
        return false;
    };
    let segments: Vec<&str> = rest.split('/').collect();
    match segments.as_slice() {
        ["main.rs"] => true,
        [_dir, "main.rs"] => false,
        [file] => autobins_off && file.strip_suffix(".rs").is_some_and(module_segment),
        [dir, "mod.rs"] => module_segment(dir),
        [dir, rest @ ..] => {
            autobins_off
                && !rest.is_empty()
                && rest
                    .last()
                    .is_some_and(|file| file.strip_suffix(".rs").is_some_and(module_segment))
                && rest.iter().all(|segment| {
                    segment
                        .strip_suffix(".rs")
                        .map_or_else(|| module_segment(segment), module_segment)
                })
                && module_segment(dir)
        }
        _ => false,
    }
}

fn module_segment(segment: &str) -> bool {
    !segment.is_empty()
        && segment
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

/// `autobins = false` inside `[package]` (line-level; Cargo only accepts it there).
fn autobins_disabled(cargo_toml: &str) -> bool {
    let mut in_package = false;
    for raw in cargo_toml.lines() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if let Some(header) = line
            .strip_prefix('[')
            .and_then(|rest| rest.strip_suffix(']'))
        {
            in_package = header.trim() == "package";
            continue;
        }
        if !in_package {
            continue;
        }
        if let Some((key, value)) = line.split_once('=') {
            if key.trim() == "autobins" && value.trim() == "false" {
                return true;
            }
        }
    }
    false
}

fn layer_matches(path: &str, layer: &str) -> bool {
    match layer {
        "lib" => [
            "software/contracts/src/",
            "software/foc-fast-core/src/",
            "software/algorithms/src/",
            "software/motor-safety/src/",
        ]
        .iter()
        .any(|p| path.starts_with(p)),
        "bsp" => path.starts_with("software/bsp/src/"),
        "app" => path.starts_with("software/firmware/src/"),
        "dev" => true,
        _ => false,
    }
}

/// Split the doc into crate blocks: a line starting with `<dir>/` opens a block.
fn crate_sections(doc: &str, dirs: &[String]) -> Vec<(String, String)> {
    let mut sections: Vec<(String, String)> = Vec::new();
    for line in doc.lines() {
        if let Some(dir) = dirs.iter().find(|dir| line.starts_with(&format!("{dir}/"))) {
            sections.push((dir.clone(), String::new()));
        } else if let Some((_, body)) = sections.last_mut() {
            body.push_str(line);
            body.push('\n');
        }
    }
    sections
}

/// `TODO(owner, trigger):` shape.
fn owned_form(rest: &str) -> bool {
    let Some(rest) = rest.strip_prefix('(') else {
        return false;
    };
    let Some(end) = rest.find(')') else {
        return false;
    };
    if !rest[end + 1..].starts_with(':') {
        return false;
    }
    let mut parts = rest[..end].split(',');
    let owner = parts.next().unwrap_or("").trim();
    let trigger = parts.next().unwrap_or("").trim();
    !owner.is_empty() && !trigger.is_empty() && parts.next().is_none()
}

fn comment_text(line: &str) -> Option<&str> {
    line.find("//").map(|idx| &line[idx + 2..])
}

fn is_separator(text: &str) -> bool {
    text.len() >= 8
        && text
            .chars()
            .all(|c| matches!(c, '-' | '=' | '*' | '#' | '+' | '~'))
}

/// H7: active control docs have no drive-letter paths or broken links; AGENTS gate table and
/// the four `Cargo.lock` files stay in sync.
fn check_control_docs() -> CheckResult {
    let mut docs = Vec::new();
    collect_active_md(Path::new("."), &mut docs)
        .map_err(|e| fail("无法扫描活跃 Markdown 文档", vec![e.to_string()]))?;
    docs.sort();

    let mut hits = Vec::new();
    let mut link_count = 0usize;
    for file in &docs {
        let path = clean_rel(file);
        let src = read(file)?;
        let parent = Path::new(&path).parent().map(clean_rel).unwrap_or_default();
        let mut in_fence = false;
        for (idx, raw) in src.lines().enumerate() {
            let trimmed = raw.trim_start();
            if trimmed.starts_with("```") || trimmed.starts_with("~~~") {
                in_fence = !in_fence;
                continue;
            }
            if has_drive_path(raw) {
                hits.push(locate(
                    &path,
                    idx,
                    raw,
                    "禁止写入本机盘符绝对路径（换机器或 CI 即断链）",
                ));
            }
            if in_fence {
                continue;
            }
            for target in extract_md_links(raw) {
                link_count += 1;
                check_md_target(&path, &parent, idx, raw, &target, &mut hits);
            }
        }
    }

    let agents = read(Path::new("AGENTS.md"))?;
    for req in REQUIRED_AGENTS_REFS {
        if !agents.contains(req) {
            hits.push(format!("AGENTS.md 缺少必读真源/技能指针 `{req}`"));
        }
    }
    let doc_cmds = parse_agents_gate_commands(&agents);
    let expected: BTreeSet<&str> = crate::GATE_COMMANDS.iter().copied().collect();
    let actual: BTreeSet<&str> = doc_cmds.iter().map(String::as_str).collect();
    for missing in expected.difference(&actual) {
        hits.push(format!(
            "AGENTS.md §2 门禁代码块缺少 `cargo xtask {missing}`"
        ));
    }
    for extra in actual.difference(&expected) {
        hits.push(format!(
            "AGENTS.md §2 门禁代码块出现未登记门禁子命令 `cargo xtask {extra}`"
        ));
    }

    for ws in crate::WORKSPACES {
        let dir = ws.dir;
        if !Path::new(dir).join("Cargo.lock").is_file() {
            hits.push(format!(
                "workspace `{dir}` 缺少 Cargo.lock（`--locked` 无法可复现构建）"
            ));
        }
        let gi = Path::new(dir).join(".gitignore");
        if let Ok(text) = std::fs::read_to_string(&gi) {
            if text
                .lines()
                .any(|l| l.trim().trim_start_matches('/') == "Cargo.lock")
            {
                hits.push(format!(
                    "{} 忽略了 Cargo.lock（四 workspace 的 lock 必须全部入库）",
                    clean_rel(&gi)
                ));
            }
        }
    }

    if hits.is_empty() {
        Ok(format!(
            "{} 个活跃文档 / {link_count} 条相对链接 / AGENTS 命令表 / 4 份 Cargo.lock 一致",
            docs.len()
        ))
    } else {
        Err(fail("控制文档或可复现性契约漂移：", hits))
    }
}

fn collect_active_md(dir: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
    for entry in std::fs::read_dir(dir)? {
        let path = entry?.path();
        let rel_path = clean_rel(&path);
        if path.is_dir() {
            let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
            if name == "target" || IGNORED_DOC_DIRS.contains(&rel_path.as_str()) {
                continue;
            }
            if rel_path == ".scratch" {
                let handoff = path.join("handoff.md");
                if handoff.is_file() {
                    out.push(handoff);
                }
                continue;
            }
            collect_active_md(&path, out)?;
        } else if path.extension().is_some_and(|ext| ext == "md") {
            out.push(path);
        }
    }
    Ok(())
}

fn clean_rel(path: &Path) -> String {
    let raw = rel(path);
    raw.strip_prefix("./").unwrap_or(&raw).to_string()
}

/// Detect `C:\...` / `D:/...`; URI schemes (multiple letters before `:`) are allowed.
fn has_drive_path(line: &str) -> bool {
    let bytes = line.as_bytes();
    (0..bytes.len().saturating_sub(2)).any(|i| {
        let prev_ident = i > 0 && (bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');
        !prev_ident
            && bytes[i].is_ascii_alphabetic()
            && bytes[i + 1] == b':'
            && matches!(bytes[i + 2], b'/' | b'\\')
    })
}

fn extract_md_links(line: &str) -> Vec<String> {
    let stripped = strip_inline_code(line);
    let mut links = Vec::new();
    let mut rest = stripped.as_str();
    while let Some(idx) = rest.find("](") {
        let after = &rest[idx + 2..];
        let Some(end) = after.find(')') else { break };
        let token = after[..end].split_whitespace().next().unwrap_or("");
        let token = token.trim_start_matches('<').trim_end_matches('>');
        if !token.is_empty() {
            links.push(token.to_string());
        }
        rest = &after[end + 1..];
    }
    links
}

fn strip_inline_code(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut in_code = false;
    for ch in line.chars() {
        if ch == '`' {
            in_code = !in_code;
        } else if !in_code {
            out.push(ch);
        }
    }
    out
}

fn check_md_target(
    doc_path: &str,
    parent: &str,
    idx: usize,
    raw: &str,
    target: &str,
    hits: &mut Vec<String>,
) {
    if target.starts_with('#')
        || target.starts_with("http://")
        || target.starts_with("https://")
        || target.starts_with("mailto:")
    {
        return;
    }
    if target.contains("://") {
        hits.push(locate(
            doc_path,
            idx,
            raw,
            &format!("仓库文档链接不得使用外部或本机协议 `{target}`"),
        ));
        return;
    }
    let path_part = target.split('#').next().unwrap_or("");
    if path_part.is_empty() {
        return;
    }
    let joined = if parent.is_empty() {
        path_part.to_string()
    } else {
        format!("{parent}/{path_part}")
    };
    let Some(resolved) = normalize_rel_path(&joined) else {
        hits.push(locate(
            doc_path,
            idx,
            raw,
            &format!("相对链接 `{target}` 越出仓库根目录"),
        ));
        return;
    };
    if GITIGNORED_DOC_TARGETS
        .iter()
        .any(|p| resolved == *p || resolved.starts_with(&format!("{p}/")))
    {
        hits.push(locate(
            doc_path,
            idx,
            raw,
            &format!("链接 `{target}` 指向被 gitignore 的目录 `{resolved}`"),
        ));
    } else if !Path::new(&resolved).exists() {
        hits.push(locate(
            doc_path,
            idx,
            raw,
            &format!("断链：`{target}`（解析为 `{resolved}`）不存在"),
        ));
    }
}

fn normalize_rel_path(path: &str) -> Option<String> {
    let normalized = path.replace('\\', "/");
    let mut stack: Vec<&str> = Vec::new();
    for seg in normalized.split('/') {
        match seg {
            "" | "." => {}
            ".." => {
                stack.pop()?;
            }
            other => stack.push(other),
        }
    }
    Some(stack.join("/"))
}

fn parse_agents_gate_commands(agents_md: &str) -> Vec<String> {
    let (mut in_sec2, mut in_fence, mut cmds) = (false, false, Vec::new());
    for line in agents_md.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("## 2.") {
            in_sec2 = true;
            continue;
        }
        if in_sec2 && trimmed.starts_with("## ") {
            break;
        }
        if !in_sec2 {
            continue;
        }
        if trimmed.starts_with("```") {
            if in_fence {
                break;
            }
            in_fence = true;
        } else if in_fence {
            if let Some(sub) = trimmed
                .strip_prefix("cargo xtask ")
                .and_then(|rest| rest.split_whitespace().next())
            {
                cmds.push(sub.to_string());
            }
        }
    }
    cmds
}

#[cfg(test)]
mod tests {
    use super::{
        autobins_disabled, bin_path_allowed, covering_rows, extract_md_links, has_drive_path,
        normalize_rel_path, parse_agents_gate_commands, parse_module_registry, path_matches_id,
        scan_comment_source, todo_state, valid_module_id, ModuleRow, REGISTRY_END, REGISTRY_START,
    };

    fn doc(rows: &str) -> String {
        format!("{REGISTRY_START}\n| module id | path | owner | state | contract |\n|---|---|---|---|---|\n{rows}\n{REGISTRY_END}\n")
    }

    fn hits(src: &str) -> Vec<String> {
        let mut out = Vec::new();
        scan_comment_source("software/algorithms/src/demo.rs", src, &mut out);
        out
    }

    fn is_bin_tree_file(path: &str) -> bool {
        super::is_module_tree_file(path)
    }

    #[test]
    fn registry_rows_need_five_columns() {
        let ok = doc("| `lib.motor.chain_pid` | `software/algorithms/src/motor/chain_pid.rs` | `current @8` | impl | PI |");
        let rows = parse_module_registry(&ok).expect("5 columns must parse");
        assert_eq!(
            (rows.len(), rows[0].state.as_str(), rows[0].owner.as_str()),
            (1, "impl", "current @8")
        );
        let bad = doc("| `lib.motor.chain_pid` | `software/algorithms/src/motor/chain_pid.rs` | `current @8` | PI |");
        assert!(parse_module_registry(&bad).is_err());
    }

    fn row(id: &str, path: &str) -> ModuleRow {
        ModuleRow {
            id: id.to_string(),
            path: path.to_string(),
            owner: "bringup".to_string(),
            state: "impl".to_string(),
            contract: "test".to_string(),
        }
    }

    #[test]
    fn bin_module_registry_accepts_standard_rust_layouts() {
        assert!(valid_module_id("app.motor.service_diagnostics"));
        assert!(!valid_module_id("app.motor.handler"));

        let mod_rs = "software/firmware/src/bin/diagnostics/mod.rs";
        assert!(!is_bin_tree_file(mod_rs));
        assert!(path_matches_id(
            mod_rs,
            "app.motor.service_diagnostics",
            false
        ));
        assert!(path_matches_id(
            "software/firmware/src/bin/main.rs",
            "app.motor.task_bringup",
            false
        ));
        assert!(path_matches_id(
            "software/firmware/src/bin/trace/mod.rs",
            "app.motor.service_trace",
            false
        ));
        assert!(
            !path_matches_id(mod_rs, "lib.motor.service_diagnostics", false),
            "bin modules live in the app layer"
        );

        let flat = "software/firmware/src/bin/diagnostics.rs";
        assert!(!bin_path_allowed(flat, false));
        assert!(bin_path_allowed(flat, true));
        assert!(path_matches_id(flat, "app.motor.service_diagnostics", true));
        assert!(!path_matches_id(
            flat,
            "app.motor.service_diagnostics",
            false
        ));
        assert!(path_matches_id(
            "software/firmware/src/bin/diagnostics/helper.rs",
            "app.motor.service_diagnostics",
            true
        ));
        assert!(!path_matches_id(
            "software/firmware/src/bin/diagnostics/helper.rs",
            "app.motor.service_diagnostics",
            false
        ));
        assert!(
            !bin_path_allowed("software/firmware/src/bin/diagnostics/main.rs", false),
            "a nested main.rs is an extra Cargo bin target"
        );
        assert!(
            !bin_path_allowed("software/firmware/src/bin/diagnostics/main.rs", true),
            "no explicit [[bin]] configuration exists for a nested main.rs"
        );
        assert!(!path_matches_id(
            "software/firmware/src/bin/diagnostics/main.rs",
            "app.motor.service_diagnostics",
            true
        ));
        assert!(!bin_path_allowed(
            "software/firmware/src/bin/Bad-Name.rs",
            true
        ));
        assert!(!bin_path_allowed(
            "software/contracts/src/bin/diagnostics.rs",
            true
        ));

        assert!(autobins_disabled(
            "[package]\nname = \"mit-motor\"\nautobins = false\n"
        ));
        assert!(autobins_disabled("[package]\nautobins=false # off\n"));
        assert!(!autobins_disabled("[package]\nname = \"mit-motor\"\n"));
        assert!(!autobins_disabled("[dependencies]\nautobins = false\n"));
    }

    fn trace_rows() -> Vec<ModuleRow> {
        vec![row(
            "app.motor.service_diagnostics",
            "software/firmware/src/bin/trace/mod.rs",
        )]
    }

    #[test]
    fn bin_module_registry_rejects_unregistered_files() {
        let rows = trace_rows();
        assert_eq!(
            covering_rows("software/firmware/src/bin/trace/mod.rs", &rows).len(),
            1
        );
        assert_eq!(
            covering_rows("software/firmware/src/bin/trace/helper.rs", &rows).len(),
            1,
            "a registered mod.rs header owns its child modules"
        );
        assert!(
            covering_rows("software/firmware/src/bin/rogue.rs", &rows).is_empty(),
            "any src/bin file without a registration row must FAIL coverage"
        );
        assert!(!valid_module_id("app.motor.manager"));
    }

    #[test]
    fn bin_module_registry_does_not_cover_sibling_rs_bin() {
        assert!(
            covering_rows("software/firmware/src/bin/trace.rs", &trace_rows()).is_empty(),
            "trace/mod.rs must not cover the sibling trace.rs Cargo bin target"
        );
    }

    #[test]
    fn bin_module_registry_does_not_cover_nested_main_bin() {
        assert!(
            covering_rows("software/firmware/src/bin/trace/main.rs", &trace_rows()).is_empty(),
            "trace/mod.rs must not cover trace/main.rs, an auto-discovered Cargo bin"
        );
        assert!(
            !bin_path_allowed("software/firmware/src/bin/trace/main.rs", true),
            "a nested main.rs is an extra Cargo bin target even with autobins = false"
        );
    }

    #[test]
    fn todo_state_ignores_doc_mentions() {
        let dir = std::env::temp_dir().join(format!("mit-motor-hygiene-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("temp dir");
        for (name, src, want) in [
            (
                "mention.rs",
                "//! still todo!() here\npub fn f() {}\n",
                false,
            ),
            ("trailing.rs", "pub fn f() {} // 曾用 todo!() 占位\n", false),
            ("stub.rs", "pub fn f() {\n    todo!()\n}\n", true),
        ] {
            let path = dir.join(name);
            std::fs::write(&path, src).expect("write");
            assert_eq!(
                todo_state(path.to_str().expect("utf-8 path")).expect("scan"),
                want,
                "{name}"
            );
        }
        std::fs::remove_dir_all(&dir).expect("cleanup");
    }

    #[test]
    fn drive_path_detector_flags_windows_paths_but_allows_urls() {
        assert!(has_drive_path(
            r"参考仓库：D:\STM32_LQY\Rust\mit-motor\docs\ref"
        ));
        assert!(has_drive_path("上位法：`C:/Users/33696/.agents/AGENTS.md`"));
        assert!(has_drive_path("[x](file:///d:/foo/bar.md)"));
        assert!(!has_drive_path("见 <https://doc.rust-lang.org/rustdoc/>"));
        assert!(!has_drive_path("上位法：`~/.agents/AGENTS.md`"));
    }

    #[test]
    fn md_link_extractor_skips_inline_code_and_normalizes_paths() {
        assert_eq!(
            extract_md_links("读 `[fake](nope.md)` 与 [`INDEX`](../docs/INDEX.md#s1)"),
            vec!["../docs/INDEX.md#s1"]
        );
        assert_eq!(
            normalize_rel_path("docs/../.scratch/handoff.md"),
            Some(".scratch/handoff.md".to_string())
        );
        assert_eq!(normalize_rel_path("../outside.md"), None);
    }

    #[test]
    fn agents_gate_parser_reads_section_two_block() {
        let sample = "\
## 1. 红线
```sh
cargo xtask fake
```
## 2. 门禁命令
```sh
cargo xtask test        # host
cargo xtask hygiene     # H2-H7
```
## 3. 边界
";
        assert_eq!(parse_agents_gate_commands(sample), vec!["test", "hygiene"]);
    }

    #[test]
    fn comment_gate_blocks_patch_history_and_prose_walls() {
        let bad_history = "// 旧实现这里会把速度拉死\n/// 本次修复 P0-1 的方向问题\n// 需要注意的是，也就是说这里有背景知识\nfn f() {}\n";
        assert_eq!(hits(bad_history).len(), 3);
        assert_eq!(
            hits("// 1\n// 2\n// 3\n// 4\n// 5\n// 6\nfn g() {}\n").len(),
            1
        );
        let bad_doc = "/// 1\n/// 2\n/// 3\n/// 4\n/// 5\n/// 6\n/// 7\n/// 8\n/// 9\n/// 10\n/// 11\npub fn h() {}\n";
        assert_eq!(hits(bad_doc).len(), 1);
        let ok_doc = "\
/// 状态迁移纯函数（避免下游看到陈旧值）。
///
/// # Errors
/// - a
/// - b
/// - c
/// - d
/// - e
/// - f
/// - g
/// - h
/// - i
/// - j
/// - k
pub fn ok() {
    // 单行物理公式：r = cᵀd。
}
";
        assert!(hits(ok_doc).is_empty());
    }
}
