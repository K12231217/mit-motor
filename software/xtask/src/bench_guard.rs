//! Machine-wide single-board hardware mutex and sandbox role gate.
//!
//! Every hardware-touching command acquires [`BenchGuard`]: sandbox roles are rejected
//! (exit 42) and an OS exclusive lock on one lockfile serializes parallel worktrees.

use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use crate::{TaskError, EXIT_CIRCUIT_SCOPE};

pub struct BenchGuard {
    file: File,
    path: PathBuf,
}

impl BenchGuard {
    pub fn acquire(wait_secs: u64) -> Result<Self, TaskError> {
        check_hardware_role(&crate::policy::runtime_role())?;
        Self::acquire_at(&default_lock_path(), wait_secs)
    }

    fn acquire_at(path: &Path, wait_secs: u64) -> Result<Self, TaskError> {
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
        loop {
            match file.try_lock() {
                Ok(()) => break,
                Err(std::fs::TryLockError::WouldBlock)
                    if start.elapsed() >= Duration::from_secs(wait_secs) =>
                {
                    return Err(TaskError::generic(format!(
                        "board mutex busy ({}): another bench process holds the hardware lock ({})",
                        path.display(),
                        holder_info(path)
                    )));
                }
                Err(std::fs::TryLockError::WouldBlock) => thread::sleep(Duration::from_millis(200)),
                Err(std::fs::TryLockError::Error(e)) => {
                    return Err(TaskError::generic(format!(
                        "OS lock error on {}: {e}",
                        path.display()
                    )));
                }
            }
        }

        let cwd = std::env::current_dir()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|_| "?".to_string());
        let since = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let _ = file.set_len(0);
        let _ = file.seek(SeekFrom::Start(0));
        let _ = writeln!(
            file,
            "pid={}\nworktree={cwd}\nsince_unix={since}",
            std::process::id()
        );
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

fn check_hardware_role(role: &str) -> Result<(), TaskError> {
    if role.starts_with("sandbox") {
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!("CIRCUIT_BREAK: SANDBOX_HW_FORBIDDEN (MIT_MOTOR_ROLE=`{role}` cannot access J-Link/STM32 hardware; hardware bench is Adjudicator/human only)"),
        ));
    }
    Ok(())
}

fn default_lock_path() -> PathBuf {
    if let Ok(custom) = std::env::var("MIT_MOTOR_BENCH_LOCK") {
        if !custom.trim().is_empty() {
            return PathBuf::from(custom);
        }
    }
    if cfg!(windows) {
        if let Ok(local) = std::env::var("LOCALAPPDATA") {
            return PathBuf::from(local).join("mit-motor").join("bench.lock");
        }
    } else if let Ok(runtime) = std::env::var("XDG_RUNTIME_DIR") {
        return PathBuf::from(runtime).join("mit-motor-bench.lock");
    }
    std::env::temp_dir().join("mit-motor-bench.lock")
}

fn holder_info(path: &Path) -> String {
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
            assert_eq!(
                check_hardware_role(role)
                    .expect_err("sandbox must be blocked")
                    .code,
                EXIT_CIRCUIT_SCOPE
            );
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
            assert!(
                BenchGuard::acquire_at(&lock_path, 0).is_err(),
                "second concurrent lock must fail"
            );
        }
        let _reacquired =
            BenchGuard::acquire_at(&lock_path, 0).expect("re-acquire after drop succeeds");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
