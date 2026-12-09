//! 12 B `RawTraceFrame` 的十进制 CSV 桥。

use std::fmt::Display;
use std::str::FromStr;

use contracts::motor::protocol_safety::RawTraceFrame;

pub const RAW_TRACE_CSV_HEADER: &str = "tick,code_a,code_b,code_c,flags";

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
        if !trimmed.is_empty() {
            frames.push(frame_from_columns(
                &trimmed.split(',').collect::<Vec<_>>(),
                index + 1,
            )?);
        }
    }
    Ok(frames)
}

pub(crate) fn frame_from_columns(columns: &[&str], line: usize) -> Result<RawTraceFrame, String> {
    let [tick_text, a_text, b_text, c_text, flags_text] = columns else {
        return Err(format!("第 {line} 行应有 5 列，实际 {} 列", columns.len()));
    };
    Ok(RawTraceFrame {
        tick: parse_field(tick_text, line, "tick")?,
        code: [
            parse_field(a_text, line, "code_a")?,
            parse_field(b_text, line, "code_b")?,
            parse_field(c_text, line, "code_c")?,
        ],
        flags: parse_field(flags_text, line, "flags")?,
    })
}

pub fn frames_to_csv(frames: &[RawTraceFrame]) -> String {
    let mut out = String::from(RAW_TRACE_CSV_HEADER);
    out.push('\n');
    for frame in frames {
        let [code_a, code_b, code_c] = frame.code;
        out.push_str(&format!(
            "{},{code_a},{code_b},{code_c},{}\n",
            frame.tick, frame.flags
        ));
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
