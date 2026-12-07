//! 12 B `RawTraceFrame` 的十进制 CSV 桥：列固定、行容错、越界即拒。
//!
//! 表头是 `tick,code_a,code_b,code_c,flags`；数据行只接受十进制整数，
//! 标志位语义仍由 `contracts::motor::protocol_safety` 的 `FLAG_*` 定义。

use std::fmt::Display;
use std::str::FromStr;

use contracts::motor::protocol_safety::RawTraceFrame;

/// CSV 表头，逐字符固定。
pub const RAW_TRACE_CSV_HEADER: &str = "tick,code_a,code_b,code_c,flags";

/// CSV → 12 B 原始帧；拒绝列数不符、非十进制整数与 `u16`/`u32` 越界。
pub fn frames_from_csv(csv: &str) -> Result<Vec<RawTraceFrame>, String> {
    let mut lines = csv.lines().enumerate();
    let Some((header_index, header)) = lines.next() else {
        return Err("CSV 为空：缺少表头".to_string());
    };
    if header.trim() != RAW_TRACE_CSV_HEADER {
        return Err(format!(
            "第 {} 行表头应为 `{RAW_TRACE_CSV_HEADER}`，实际为 `{}`",
            header_index + 1,
            header.trim()
        ));
    }
    let mut frames = Vec::new();
    for (index, line) in lines {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let columns: Vec<&str> = trimmed.split(',').collect();
        frames.push(frame_from_columns(&columns, index + 1)?);
    }
    Ok(frames)
}

/// 五列文本 → 原始帧；列数不符、非十进制整数与 `u16`/`u32` 越界都在此拒绝。
pub(crate) fn frame_from_columns(columns: &[&str], line: usize) -> Result<RawTraceFrame, String> {
    let [tick_text, a_text, b_text, c_text, flags_text] = columns else {
        return Err(format!("第 {line} 行应有 5 列，实际 {} 列", columns.len()));
    };
    let tick: u32 = parse_field(tick_text, line, "tick")?;
    let code_a: u16 = parse_field(a_text, line, "code_a")?;
    let code_b: u16 = parse_field(b_text, line, "code_b")?;
    let code_c: u16 = parse_field(c_text, line, "code_c")?;
    let flags: u16 = parse_field(flags_text, line, "flags")?;
    Ok(RawTraceFrame {
        tick,
        code: [code_a, code_b, code_c],
        flags,
    })
}

/// 12 B 原始帧 → CSV；行尾统一 `\n`，最后一帧后仍带换行。
pub fn frames_to_csv(frames: &[RawTraceFrame]) -> String {
    let mut out = String::from(RAW_TRACE_CSV_HEADER);
    out.push('\n');
    for frame in frames {
        let [code_a, code_b, code_c] = frame.code;
        out.push_str(&frame.tick.to_string());
        out.push(',');
        out.push_str(&code_a.to_string());
        out.push(',');
        out.push_str(&code_b.to_string());
        out.push(',');
        out.push_str(&code_c.to_string());
        out.push(',');
        out.push_str(&frame.flags.to_string());
        out.push('\n');
    }
    out
}

fn parse_field<T>(text: &str, line: usize, name: &str) -> Result<T, String>
where
    T: FromStr,
    T::Err: Display,
{
    text.trim()
        .parse()
        .map_err(|error| format!("第 {line} 行 `{name}` 非法（`{}`）：{error}", text.trim()))
}
