//! Machine-wide single-board hardware mutex & sandbox role gate.
//!
//! Every `xtask` command that touches J-Link / STM32G474 hardware (`flash`, `rtt`, `hil`,
//! `hil-bench`, `bench`, `recover`, `dac`) MUST acquire [`BenchGuard`] first:
//! 1. Rejects `MIT_MOTOR_ROLE=sandbox*` with exit 42 (sandbox agents never touch real hardware).
//! 2. Acquires an OS-level exclusive lock on the machine-wide lockfile via `File::try_lock()`
//!    so parallel worktrees/agents can never collide on the single bench board; kernel auto-unlocks
//!    even on crash or hard kill.
//!
//! Note: KA3005P bench power is operated manually by the owner (no serial PSU automation).

use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::{TaskError, EXIT_CIRCUIT_SCOPE};

/// RAII handle holding the machine-wide exclusive hardware board lock.
pub struct BenchGuard {
    file: File,
    path: PathBuf,
}

impl BenchGuard {
    /// Enforce caller role and acquire the machine-wide board lockfile (waiting up to `wait_secs`).
    pub fn acquire(wait_secs: u64) -> Result<Self, TaskError> {
        let role = std::env::var("MIT_MOTOR_ROLE").unwrap_or_default();
        check_hardware_role(&role)?;
        let path = default_lock_path();
        Self::acquire_at(&path, wait_secs)
    }

    pub fn acquire_at(path: &Path, wait_secs: u64) -> Result<Self, TaskError> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| {
                TaskError::generic(format!("cannot create lock dir {}: {e}", parent.display()))
            })?;
        }

        let mut file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)
            .map_err(|e| {
                TaskError::generic(format!("cannot open board lock {}: {e}", path.display()))
            })?;

        let start = Instant::now();
        let deadline = Duration::from_secs(wait_secs);
        loop {
            match file.try_lock() {
                Ok(()) => break,
                Err(std::fs::TryLockError::WouldBlock) => {
                    if start.elapsed() >= deadline {
                        let holder = read_holder_info(path);
                        return Err(TaskError::generic(format!(
                            "board mutex busy ({}): another bench process holds the hardware lock ({holder})",
                            path.display()
                        )));
                    }
                    thread::sleep(Duration::from_millis(200));
                }
                Err(std::fs::TryLockError::Error(e)) => {
                    return Err(TaskError::generic(format!(
                        "OS lock error on {}: {e}",
                        path.display()
                    )));
                }
            }
        }

        // Stamp owner metadata while holding the exclusive lock.
        let pid = std::process::id();
        let cwd = std::env::current_dir()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|_| "?".to_string());
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let _ = file.set_len(0);
        let _ = file.seek(SeekFrom::Start(0));
        let _ = writeln!(file, "pid={pid}\nworktree={cwd}\nsince_unix={ts}");
        let _ = file.flush();

        Ok(Self {
            file,
            path: path.to_path_buf(),
        })
    }

    #[cfg(test)]
    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for BenchGuard {
    fn drop(&mut self) {
        let _ = self.file.unlock();
        let _ = &self.path;
    }
}

/// Reject sandbox roles from any real hardware access (exit 42).
pub fn check_hardware_role(role: &str) -> Result<(), TaskError> {
    if role.starts_with("sandbox") {
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!(
                "CIRCUIT_BREAK: SANDBOX_HW_FORBIDDEN (MIT_MOTOR_ROLE=`{role}` cannot access \
                 J-Link/STM32 hardware; hardware bench is Adjudicator/human only)"
            ),
        ));
    }
    Ok(())
}

pub fn default_lock_path() -> PathBuf {
    if let Ok(custom) = std::env::var("MIT_MOTOR_BENCH_LOCK") {
        if !custom.trim().is_empty() {
            return PathBuf::from(custom);
        }
    }
    if cfg!(windows) {
        if let Ok(local_app_data) = std::env::var("LOCALAPPDATA") {
            return PathBuf::from(local_app_data)
                .join("mit-motor")
                .join("bench.lock");
        }
    } else if let Ok(runtime_dir) = std::env::var("XDG_RUNTIME_DIR") {
        return PathBuf::from(runtime_dir).join("mit-motor-bench.lock");
    }
    std::env::temp_dir().join("mit-motor-bench.lock")
}

fn read_holder_info(path: &Path) -> String {
    let mut text = String::new();
    if let Ok(mut f) = File::open(path) {
        let _ = f.read_to_string(&mut text);
    }
    let summary = text
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .collect::<Vec<_>>()
        .join(", ");
    if summary.is_empty() {
        "holder info unavailable".to_string()
    } else {
        summary
    }
}

#[cfg(test)]
mod tests {
    use super::{check_hardware_role, BenchGuard};
    use crate::EXIT_CIRCUIT_SCOPE;

    #[test]
    fn sandbox_role_is_blocked_from_hardware_access() {
        for role in ["sandbox", "sandbox-prod", "sandbox-explore"] {
            let err = check_hardware_role(role).expect_err("sandbox must be blocked");
            assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        }
        assert!(check_hardware_role("adjudicator").is_ok());
        assert!(check_hardware_role("").is_ok());
    }

    #[test]
    fn board_lock_is_mutually_exclusive_and_releases_on_drop() {
        let dir = std::env::temp_dir().join(format!("mit-motor-lock-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let lock_path = dir.join("bench.lock");

        {
            let guard = BenchGuard::acquire_at(&lock_path, 0).expect("first lock succeeds");
            assert_eq!(guard.path(), lock_path.as_path());
            let second = BenchGuard::acquire_at(&lock_path, 0);
            assert!(second.is_err(), "second concurrent lock must fail");
        }

        // After drop, acquiring again must succeed.
        let _reacquired =
            BenchGuard::acquire_at(&lock_path, 0).expect("re-acquire after drop succeeds");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
