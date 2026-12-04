//! 把编译期物理参数导出为扁平 JSON；可选参数 1 为输出路径。

use std::process::ExitCode;

fn main() -> ExitCode {
    let json = sim_replay::render_sim_params_json();
    match std::env::args().nth(1) {
        Some(path) => match std::fs::write(&path, format!("{json}\n")) {
            Ok(()) => ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("写入 {path} 失败：{error}");
                ExitCode::FAILURE
            }
        },
        None => {
            println!("{json}");
            ExitCode::SUCCESS
        }
    }
}
