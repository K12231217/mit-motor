//! 协作卫生检查：docs/archive/agent-guardrails.md 的 H2 / H4 / H5 / H6 / H7 / H8。
//!
//! 扫描随固件发布的三个源码树，`xtask` 自身不扫（检查器里的标记字符串会被自己命中）。
//! 注释识别是行级的：`//` 之后到行尾算注释文本，字符串字面量里出现 `//` 会误判；
//! 三个源码树当前没有这种写法。任何命中一律 FAIL，不降级成警告。

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use crate::fs::{collect_rs, rel};

const SCAN_ROOTS: [&str; 6] = [
    "software/contracts/src",
    "software/foc-fast-core/src",
    "software/bsp/src",
    "software/algorithms/src",
    "software/motor-safety/src",
    "software/firmware/src",
];
const COMMENT_EXTRA_ROOTS: [&str; 2] = ["software/sim-replay/src", "software/sim-replay/tests"];
const ARCH_DOC: &str = "docs/software-architecture.md";
const REGISTRY_START: &str = "<!-- module-registry:start -->";
const REGISTRY_END: &str = "<!-- module-registry:end -->";
const LAYERS: [&str; 4] = ["app", "dev", "bsp", "lib"];
const DOMAINS: [&str; 4] = ["joint", "motor", "rc", "imu"];
const ROLES: [&str; 6] = ["task", "service", "protocol", "bus", "config", "chain"];
/// 必须带 owner 与触发条件的标记。
const OWNED_MARKERS: [&str; 2] = ["TODO", "FIXME"];
/// 无条件禁止的捷径标记：它们本身就是"先这样，以后再说"。
const FORBIDDEN_MARKERS: [&str; 2] = ["XXX", "HACK"];
/// 禁止出现在源码注释中的历史叙事、补丁辩词、过程工单号与 AI 背景废话。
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
/// 实现内 `//` 连续注释块最大行数（只准写 1–5 行精炼不变量，禁止长篇背景墙）。
const MAX_INLINE_COMMENT_LINES: usize = 5;
/// 项级 `///` 连续文档块最大纯散文行数（不含标题、列表、表格、代码围栏）。
const MAX_ITEM_DOC_PROSE_LINES: usize = 10;
/// 模块头 `//!` 连续文档块最大纯散文行数（不含标题、列表、表格、代码围栏）。
const MAX_MODULE_DOC_PROSE_LINES: usize = 14;

type CheckResult = Result<String, (String, Vec<String>)>;

/// 跑 H2 / H5 / H4 / H6 / H7 / H8 并打印报告；有 FAIL 则返回错误（main 映射成退出码 1）。
pub fn run() -> Result<(), String> {
    let checks: [(&str, CheckResult); 6] = [
        ("H2", check_todo_ownership()),
        ("H5", check_comment_markers()),
        ("H4", check_module_docs()),
        ("H6", check_module_registry()),
        ("H7", check_control_docs()),
        ("H8", crate::anchors::check_iron_plates()),
    ];

    let mut failed = false;
    for (id, outcome) in checks {
        match outcome {
            Ok(summary) => println!("PASS  {id}  {summary}"),
            Err((summary, hits)) => {
                failed = true;
                println!("FAIL  {id}  {summary}");
                for hit in hits {
                    println!("          {hit}");
                }
            }
        }
    }

    println!();
    if failed {
        println!("hygiene: FAIL —— 见上面 FAIL 行");
        Err(String::new())
    } else {
        println!("hygiene: PASS —— H2/H4/H5/H6/H7/H8 全部通过");
        Ok(())
    }
}

/// H2 —— `TODO` / `FIXME` 只能是 `TODO(owner, trigger): 说明`；`XXX` / `HACK` 一律禁止。
fn check_todo_ownership() -> CheckResult {
    let files = rust_files()?;
    let mut hits = Vec::new();
    let mut scanned = 0usize;

    for file in &files {
        let path = rel(file);
        let src = read(file)?;
        scanned += 1;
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
            "{scanned} 个文件：TODO/FIXME 均带 owner 与触发条件"
        ))
    } else {
        Err(("以下标记没有责任人、触发条件或本身被禁：".to_string(), hits))
    }
}

/// H5 —— 注释只允许 // / /// / //!，禁止历史/补丁辩词、ASCII 分隔线与长篇背景散文墙。
fn check_comment_markers() -> CheckResult {
    let mut files = rust_files()?;
    for root in COMMENT_EXTRA_ROOTS {
        let dir = Path::new(root);
        if dir.exists() {
            collect_rs(dir, &mut files)
                .map_err(|e| (format!("无法扫描 {root}"), vec![e.to_string()]))?;
        }
    }
    files.sort();
    files.dedup();

    let mut hits = Vec::new();
    let mut scanned = 0usize;

    for file in &files {
        let path = rel(file);
        let src = read(file)?;
        scanned += 1;
        scan_comment_source(&path, &src, &mut hits);
    }

    if hits.is_empty() {
        Ok(format!(
            "{scanned} 个文件：注释无块注释/分隔线/补丁历史辩词，且无超长散文墙"
        ))
    } else {
        Err(("以下注释违反注释结构与精简门禁：".to_string(), hits))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CommentKind {
    ModuleDoc,
    ItemDoc,
    Inline,
}

fn classify_comment_line(trimmed: &str) -> Option<(CommentKind, &str)> {
    if let Some(rest) = trimmed.strip_prefix("//!") {
        Some((CommentKind::ModuleDoc, rest.trim()))
    } else if let Some(rest) = trimmed.strip_prefix("///") {
        Some((CommentKind::ItemDoc, rest.trim()))
    } else if let Some(rest) = trimmed.strip_prefix("//") {
        Some((CommentKind::Inline, rest.trim()))
    } else {
        None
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

fn flush_comment_block(
    path: &str,
    kind: CommentKind,
    start_idx: usize,
    first_line: &str,
    raw_lines: usize,
    prose_lines: usize,
    hits: &mut Vec<String>,
) {
    match kind {
        CommentKind::Inline if raw_lines > MAX_INLINE_COMMENT_LINES => {
            hits.push(locate(
                path,
                start_idx,
                first_line,
                &format!(
                    "连续 `//` 注释 {raw_lines} 行 > {MAX_INLINE_COMMENT_LINES} 行（禁背景废话墙，改用代码自解释）"
                ),
            ));
        }
        CommentKind::ItemDoc if prose_lines > MAX_ITEM_DOC_PROSE_LINES => {
            hits.push(locate(
                path,
                start_idx,
                first_line,
                &format!(
                    "`///` 纯散文 {prose_lines} 行 > {MAX_ITEM_DOC_PROSE_LINES} 行（只写契约/公式/量纲）"
                ),
            ));
        }
        CommentKind::ModuleDoc if prose_lines > MAX_MODULE_DOC_PROSE_LINES => {
            hits.push(locate(
                path,
                start_idx,
                first_line,
                &format!(
                    "`//!` 纯散文 {prose_lines} 行 > {MAX_MODULE_DOC_PROSE_LINES} 行（只写模块边界与不变量）"
                ),
            ));
        }
        _ => {}
    }
}

fn scan_comment_source(path: &str, src: &str, hits: &mut Vec<String>) {
    let mut active: Option<(CommentKind, usize, &str, usize, usize, bool)> = None;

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
            for phrase in FORBIDDEN_COMMENT_PHRASES {
                if text.contains(phrase) {
                    hits.push(locate(
                        path,
                        idx,
                        raw,
                        &format!("禁止历史/补丁辩词注释 `{phrase}`（注释只写当前物理模型与契约）"),
                    ));
                    break;
                }
            }
        }

        match classify_comment_line(trimmed) {
            Some((kind, body)) => {
                let is_fence = body.starts_with("```");
                if let Some((cur_kind, start_idx, first_line, raw_lines, prose_lines, in_fence)) =
                    active
                {
                    if cur_kind == kind {
                        let next_fence = if is_fence { !in_fence } else { in_fence };
                        let add_prose =
                            usize::from(!in_fence && !is_fence && !is_structured_doc_line(body));
                        active = Some((
                            cur_kind,
                            start_idx,
                            first_line,
                            raw_lines + 1,
                            prose_lines + add_prose,
                            next_fence,
                        ));
                        continue;
                    }
                    flush_comment_block(
                        path,
                        cur_kind,
                        start_idx,
                        first_line,
                        raw_lines,
                        prose_lines,
                        hits,
                    );
                }
                let add_prose = usize::from(!is_fence && !is_structured_doc_line(body));
                active = Some((kind, idx, raw, 1, add_prose, is_fence));
            }
            None => {
                if let Some((cur_kind, start_idx, first_line, raw_lines, prose_lines, _)) =
                    active.take()
                {
                    flush_comment_block(
                        path,
                        cur_kind,
                        start_idx,
                        first_line,
                        raw_lines,
                        prose_lines,
                        hits,
                    );
                }
            }
        }
    }

    if let Some((cur_kind, start_idx, first_line, raw_lines, prose_lines, _)) = active {
        flush_comment_block(
            path,
            cur_kind,
            start_idx,
            first_line,
            raw_lines,
            prose_lines,
            hits,
        );
    }
}

/// H4 —— 每个模块文件都必须出现在 docs/software-architecture.md 对应 crate 的文件树里。
///
/// 不做"自动生成 FEATURE_MAP"：那会造出第二份架构真源（PRE-10）。这里只查
/// "新文件是否写进了唯一真源"，文档腐烂在新增文件那一刻就报错。
fn check_module_docs() -> CheckResult {
    let doc = std::fs::read_to_string(ARCH_DOC)
        .map_err(|e| (format!("无法读取 {ARCH_DOC}"), vec![e.to_string()]))?;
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
        Err(("以下模块没有写进文件架构：".to_string(), hits))
    }
}

struct ModuleRow {
    id: String,
    path: String,
    owner: String,
    state: String,
    contract: String,
}

/// H6 —— 模块注册表：每个源码文件恰好归一个模块，模块 ID 唯一且四轴合法。
///
/// 模块名不是文件名，而是 `<layer>.<domain>.<role>[.<qualifier>]`；path 只是存储位置。
/// 这条检查把"名字没有第二种选择"变成机器判据：重复 ID、非法角色、两个模块抢同一文件
/// 都直接 FAIL。
fn check_module_registry() -> CheckResult {
    let doc = std::fs::read_to_string(ARCH_DOC)
        .map_err(|e| (format!("无法读取 {ARCH_DOC}"), vec![e.to_string()]))?;
    let rows = parse_module_registry(&doc)?;
    let files = rust_files()?;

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
        if !path_matches_id(&row.path, &row.id) {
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
        let mut matches = rows.iter().filter(|row| path_covered(&path, &row.path));
        let first = matches.next();
        let second = matches.next();
        match (first, second) {
            (Some(_), None) => {}
            (None, _) => hits.push(format!(
                "{path}：没有模块注册项（{ARCH_DOC} 的 module-registry 表）"
            )),
            (Some(a), Some(b)) => hits.push(format!(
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
        Err(("模块注册表不成立：".to_string(), hits))
    }
}

fn parse_module_registry(doc: &str) -> Result<Vec<ModuleRow>, (String, Vec<String>)> {
    let Some(start) = doc.find(REGISTRY_START) else {
        return Err((
            format!("{ARCH_DOC} 缺 {REGISTRY_START}"),
            vec!["模块注册表必须带 start/end 标记".to_string()],
        ));
    };
    let rest = &doc[start + REGISTRY_START.len()..];
    let Some(end) = rest.find(REGISTRY_END) else {
        return Err((
            format!("{ARCH_DOC} 缺 {REGISTRY_END}"),
            vec!["模块注册表必须带 start/end 标记".to_string()],
        ));
    };

    let mut rows = Vec::new();
    let mut hits = Vec::new();
    for (idx, raw) in rest[..end].lines().enumerate() {
        let line = raw.trim();
        if !line.starts_with('|')
            || line.starts_with("|---")
            || line.contains("module id")
            || line.is_empty()
        {
            continue;
        }
        let cells: Vec<&str> = line.trim_matches('|').split('|').map(str::trim).collect();
        if cells.len() != 5 {
            hits.push(format!("注册表第 {} 行：需要 5 列", idx + 1));
            continue;
        }
        rows.push(ModuleRow {
            id: strip_ticks(cells[0]).to_string(),
            path: strip_ticks(cells[1]).to_string(),
            owner: strip_ticks(cells[2]).to_string(),
            state: strip_ticks(cells[3]).to_string(),
            contract: strip_ticks(cells[4]).to_string(),
        });
    }

    if !hits.is_empty() {
        return Err(("模块注册表格式错误：".to_string(), hits));
    }
    if rows.is_empty() {
        return Err((
            "模块注册表为空".to_string(),
            vec!["在 start/end 之间至少登记一个模块".to_string()],
        ));
    }
    Ok(rows)
}

/// 注册表 path（文件或目录）里是否有真正的 `todo!()`：文档注释里提到它不算。
fn todo_state(path: &str) -> std::io::Result<bool> {
    let root = Path::new(path);
    let mut files = Vec::new();
    if root.is_dir() {
        collect_rs(root, &mut files)?;
    } else {
        files.push(root.to_path_buf());
    }
    for file in files {
        let src = std::fs::read_to_string(&file)?;
        let hit = src
            .lines()
            .any(|line| crate::fs::code_only(line).contains("todo!("));
        if hit {
            return Ok(true);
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
    if parts.len() != 3 {
        return false;
    }
    LAYERS.contains(&parts[0]) && DOMAINS.contains(&parts[1]) && valid_role_qualifier(parts[2])
}

fn valid_role_qualifier(part: &str) -> bool {
    ROLES.iter().any(|role| {
        part == *role
            || part
                .strip_prefix(role)
                .and_then(|rest| rest.strip_prefix('_'))
                .is_some_and(valid_qualifier)
    })
}

fn valid_qualifier(q: &str) -> bool {
    !q.is_empty()
        && q.chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

/// path 是存储位置：`foo` 覆盖 `foo.rs` 与 `foo/**`，也覆盖精确的 `foo` 文件。
fn path_covered(file: &str, prefix: &str) -> bool {
    match file.strip_prefix(prefix) {
        Some("") | Some(".rs") => true,
        Some(rest) => rest.starts_with('/'),
        None => false,
    }
}

/// `src/bin/` 下不参与 `<crate>/src/<domain>/<role>` 投影的文件：bin 入口与 bin 内子模块
/// 的路径形状由 cargo 决定，不是模块 ID 的机械投影。逐条列出，新增必须显式加行并登记
/// 模块 ID；不许再按前缀整片豁免。
const BIN_FILES: [&str; 2] = [
    "software/firmware/src/bin/main.rs",
    "software/firmware/src/bin/trace/mod.rs",
];

/// crate 根、模块树 `mod.rs` 与 `BIN_FILES` 是公共头，不是模块目录。
fn is_module_tree_file(path: &str) -> bool {
    if path.contains("/src/bin/") {
        return BIN_FILES.contains(&path);
    }
    path.ends_with("/src/lib.rs") || path.ends_with("/mod.rs")
}

fn path_matches_id(path: &str, id: &str) -> bool {
    let parts: Vec<&str> = id.split('.').collect();
    if parts.len() != 3 || !layer_matches(path, parts[0]) {
        return false;
    }
    if is_module_tree_file(path) {
        return true;
    }
    let Some((_, after_src)) = path.split_once("/src/") else {
        return false;
    };
    let suffix = format!("{}/{}", parts[1], parts[2]);
    after_src == suffix
        || after_src == format!("{suffix}.rs")
        || after_src.starts_with(&format!("{suffix}/"))
}

fn layer_matches(path: &str, layer: &str) -> bool {
    match layer {
        "lib" => {
            path.starts_with("software/contracts/src/")
                || path.starts_with("software/foc-fast-core/src/")
                || path.starts_with("software/algorithms/src/")
                || path.starts_with("software/motor-safety/src/")
        }
        "bsp" => path.starts_with("software/bsp/src/"),
        "app" => path.starts_with("software/firmware/src/"),
        "dev" => true,
        _ => false,
    }
}

/// 按 crate 目录头把文档切成块：以 `<dir>/` 起首的行开新块，直到下一个这样的行。
fn crate_sections(doc: &str, dirs: &[String]) -> Vec<(String, String)> {
    let mut sections: Vec<(String, String)> = Vec::new();
    for line in doc.lines() {
        if let Some(dir) = dirs.iter().find(|dir| line.starts_with(&format!("{dir}/"))) {
            sections.push((dir.clone(), String::new()));
            continue;
        }
        if let Some((_, body)) = sections.last_mut() {
            body.push_str(line);
            body.push('\n');
        }
    }
    sections
}

/// `TODO(owner, trigger):` 的形态判据：两个非空字段，`(` 前紧贴标记，`:` 紧贴 `)`。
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
    let extra = parts.next().is_some();
    !owner.is_empty() && !trigger.is_empty() && !extra
}

/// 行内注释文本：`//` 之后到行尾；没有注释返回 `None`。
fn comment_text(line: &str) -> Option<&str> {
    let idx = line.find("//")?;
    Some(&line[idx + 2..])
}

fn is_separator(text: &str) -> bool {
    text.len() >= 8
        && text
            .chars()
            .all(|c| matches!(c, '-' | '=' | '*' | '#' | '+' | '~'))
}

fn rust_files() -> Result<Vec<PathBuf>, (String, Vec<String>)> {
    let mut files = Vec::new();
    for root in SCAN_ROOTS {
        collect_rs(Path::new(root), &mut files)
            .map_err(|e| (format!("无法扫描 {root}"), vec![e.to_string()]))?;
    }
    files.sort();
    Ok(files)
}

fn read(file: &Path) -> Result<String, (String, Vec<String>)> {
    std::fs::read_to_string(file)
        .map_err(|e| (format!("无法读取 {}", rel(file)), vec![e.to_string()]))
}

fn locate(path: &str, idx: usize, line: &str, why: &str) -> String {
    format!("{path}:{}: {why}\n            {}", idx + 1, line.trim())
}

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

/// H7 —— 活跃控制文档无本机盘符路径、无断链、AGENTS 门禁表与 xtask 一致、四 workspace lock 齐全。
fn check_control_docs() -> CheckResult {
    let mut docs = Vec::new();
    collect_active_md(Path::new("."), &mut docs).map_err(|e| {
        (
            "无法扫描活跃 Markdown 文档".to_string(),
            vec![e.to_string()],
        )
    })?;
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

    for ws in crate::WORKSPACE_DIRS {
        let lock = Path::new(ws).join("Cargo.lock");
        if !lock.is_file() {
            hits.push(format!(
                "workspace `{ws}` 缺少 Cargo.lock（`--locked` 无法可复现构建）"
            ));
        }
        let gi = Path::new(ws).join(".gitignore");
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
        Err(("控制文档或可复现性契约漂移：".to_string(), hits))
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

/// 识别 `C:\...`、`D:/...` 等盘符路径；排除 `https://` 等 URI scheme（冒号前有多个字母）。
fn has_drive_path(line: &str) -> bool {
    let bytes = line.as_bytes();
    for i in 0..bytes.len().saturating_sub(2) {
        let prev_is_ident = i > 0 && (bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');
        if !prev_is_ident
            && bytes[i].is_ascii_alphabetic()
            && bytes[i + 1] == b':'
            && matches!(bytes[i + 2], b'/' | b'\\')
        {
            return true;
        }
    }
    false
}

/// 提取一行内（排除反引号代码片段）全部 Markdown 行内链接 `[label](target)` 的 `target`。
fn extract_md_links(line: &str) -> Vec<String> {
    let stripped = strip_inline_code(line);
    let mut links = Vec::new();
    let mut rest = stripped.as_str();
    while let Some(idx) = rest.find("](") {
        let after = &rest[idx + 2..];
        let Some(end) = after.find(')') else {
            break;
        };
        let inner = after[..end].trim();
        let token = inner.split_whitespace().next().unwrap_or("");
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
        return;
    }
    if !Path::new(&resolved).exists() {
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

/// 解析 `AGENTS.md` §2 代码块里的 `cargo xtask <subcmd>` 子命令名。
fn parse_agents_gate_commands(agents_md: &str) -> Vec<String> {
    let mut in_sec2 = false;
    let mut in_fence = false;
    let mut cmds = Vec::new();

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
            continue;
        }
        if in_fence {
            if let Some(rest) = trimmed.strip_prefix("cargo xtask ") {
                if let Some(sub) = rest.split_whitespace().next() {
                    cmds.push(sub.to_string());
                }
            }
        }
    }
    cmds
}

#[cfg(test)]
mod tests {
    //! H6/H7 的判据必须有反例：注册表与控制文档是唯一真源，解析器放宽一格，文档就能悄悄漂移。

    use super::{
        extract_md_links, has_drive_path, normalize_rel_path, parse_agents_gate_commands,
        parse_module_registry, scan_comment_source, todo_state, REGISTRY_END, REGISTRY_START,
    };

    fn doc(rows: &str) -> String {
        format!(
            "{REGISTRY_START}\n| module id | path | owner | state | contract |\n|---|---|---|---|---|\n{rows}\n{REGISTRY_END}\n"
        )
    }

    #[test]
    fn registry_rows_need_five_columns() {
        let ok = doc("| `lib.motor.chain_pid` | `software/algorithms/src/motor/chain_pid.rs` | `current @8` | impl | PI |");
        let rows = parse_module_registry(&ok).expect("5 columns must parse");
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].state, "impl");
        assert_eq!(rows[0].owner, "current @8");

        let bad = doc("| `lib.motor.chain_pid` | `software/algorithms/src/motor/chain_pid.rs` | `current @8` | PI |");
        assert!(parse_module_registry(&bad).is_err());
    }

    #[test]
    fn todo_state_ignores_doc_mentions() {
        let dir = std::env::temp_dir().join(format!("mit-motor-hygiene-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("temp dir");

        let mention = dir.join("mention.rs");
        std::fs::write(&mention, "//! still todo!() here\npub fn f() {}\n").expect("write");
        assert!(!todo_state(mention.to_str().expect("utf-8 path")).expect("scan"));

        // 行尾注释里的 `todo!()` 同样不算桩。
        let trailing = dir.join("trailing.rs");
        std::fs::write(&trailing, "pub fn f() {} // 曾用 todo!() 占位\n").expect("write");
        assert!(!todo_state(trailing.to_str().expect("utf-8 path")).expect("scan"));

        let stub = dir.join("stub.rs");
        std::fs::write(&stub, "pub fn f() {\n    todo!()\n}\n").expect("write");
        assert!(todo_state(stub.to_str().expect("utf-8 path")).expect("scan"));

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
        let line = "读 `[fake](nope.md)` 与 [`INDEX`](../docs/INDEX.md#s1)";
        assert_eq!(extract_md_links(line), vec!["../docs/INDEX.md#s1"]);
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
        let mut hits = Vec::new();
        let bad_history =
            "// 旧实现这里会把速度拉死\n/// 本次修复 P0-1 的方向问题\n// 需要注意的是，也就是说这里有背景知识\nfn f() {}\n";
        scan_comment_source("software/algorithms/src/demo.rs", bad_history, &mut hits);
        assert_eq!(hits.len(), 3, "expected 3 history/fluff hits, got {hits:?}");

        hits.clear();
        let bad_inline = "// 1\n// 2\n// 3\n// 4\n// 5\n// 6\nfn g() {}\n";
        scan_comment_source("software/algorithms/src/demo.rs", bad_inline, &mut hits);
        assert_eq!(hits.len(), 1, "expected 1 inline wall hit, got {hits:?}");

        hits.clear();
        let bad_doc = "/// 1\n/// 2\n/// 3\n/// 4\n/// 5\n/// 6\n/// 7\n/// 8\n/// 9\n/// 10\n/// 11\npub fn h() {}\n";
        scan_comment_source("software/algorithms/src/demo.rs", bad_doc, &mut hits);
        assert_eq!(hits.len(), 1, "expected 1 doc prose hit, got {hits:?}");

        hits.clear();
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
        scan_comment_source("software/algorithms/src/demo.rs", ok_doc, &mut hits);
        assert!(hits.is_empty(), "valid doc should pass, got {hits:?}");
    }
}
