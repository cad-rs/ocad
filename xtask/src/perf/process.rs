//! JSON-line client for one adapter worker process.

use std::io::{BufRead, BufReader, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use cadperf_protocol::{ProtocolError, Request, Response};
use serde_json::Value;

pub enum CallError {
    Refused(ProtocolError),
    Timeout,
    Crash(String),
    Protocol(String),
}

impl CallError {
    pub fn describe(&self) -> String {
        match self {
            CallError::Refused(err) => format!("{:?}: {}", err.kind, err.reason),
            CallError::Timeout => "request timed out".to_string(),
            CallError::Crash(reason) => format!("adapter crashed: {reason}"),
            CallError::Protocol(reason) => format!("protocol error: {reason}"),
        }
    }
}

pub struct AdapterProcess {
    child: Child,
    stdin: ChildStdin,
    rx: mpsc::Receiver<Result<String, String>>,
    next_id: u64,
    dead: bool,
}

impl AdapterProcess {
    pub fn spawn(binary: &Path, cwd: &Path) -> Result<Self, String> {
        let mut child = Command::new(binary)
            .current_dir(cwd)
            .env("RAYON_NUM_THREADS", "1")
            .env("OMP_NUM_THREADS", "1")
            .env("OPENBLAS_NUM_THREADS", "1")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|e| format!("cannot spawn {}: {e}", binary.display()))?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| "adapter stdin unavailable".to_string())?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| "adapter stdout unavailable".to_string())?;
        let (tx, rx) = mpsc::channel();
        thread::spawn(move || {
            let reader = BufReader::new(stdout);
            for line in reader.lines() {
                match line {
                    Ok(line) => {
                        if tx.send(Ok(line)).is_err() {
                            break;
                        }
                    }
                    Err(err) => {
                        let _ = tx.send(Err(err.to_string()));
                        break;
                    }
                }
            }
        });
        Ok(Self {
            child,
            stdin,
            rx,
            next_id: 1,
            dead: false,
        })
    }

    pub fn call(
        &mut self,
        method: &str,
        params: Value,
        timeout: Duration,
    ) -> Result<Value, CallError> {
        if self.dead {
            return Err(CallError::Crash("process already stopped".to_string()));
        }
        let id = self.next_id;
        self.next_id += 1;
        let request = Request {
            id,
            method: method.to_string(),
            params,
        };
        let line = serde_json::to_string(&request)
            .map_err(|e| CallError::Protocol(format!("encode request: {e}")))?;
        if let Err(err) = writeln!(self.stdin, "{line}").and_then(|_| self.stdin.flush()) {
            self.kill();
            return Err(CallError::Crash(format!("write request: {err}")));
        }
        match self.rx.recv_timeout(timeout) {
            Ok(Ok(text)) => {
                let response: Response = serde_json::from_str(&text)
                    .map_err(|e| CallError::Protocol(format!("decode response {text:?}: {e}")))?;
                if response.id != id {
                    return Err(CallError::Protocol(format!(
                        "response id {} does not match request {id}",
                        response.id
                    )));
                }
                if let Some(crash) = response.crash {
                    self.mark_dead();
                    return Err(CallError::Crash(crash));
                }
                if let Some(err) = response.err {
                    return Err(CallError::Refused(err));
                }
                response
                    .ok
                    .ok_or_else(|| CallError::Protocol("response has no ok/err/crash".to_string()))
            }
            Ok(Err(reason)) => {
                self.mark_dead();
                Err(CallError::Crash(format!("read stdout: {reason}")))
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                self.kill();
                Err(CallError::Timeout)
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                self.mark_dead();
                Err(CallError::Crash("adapter closed stdout".to_string()))
            }
        }
    }

    /// Stop the worker and return its peak RSS in bytes, using the child's rusage.
    pub fn stop_and_peak_rss(&mut self) -> Option<u64> {
        if self.dead {
            return None;
        }
        let pid = self.child.id() as libc::pid_t;
        let stopped = self
            .call("shutdown", Value::Null, Duration::from_secs(1))
            .is_ok();
        if !stopped && !self.dead {
            let _ = self.child.kill();
        }
        if self.dead {
            return None;
        }
        self.dead = true;
        let mut status: libc::c_int = 0;
        let mut usage: libc::rusage = unsafe { std::mem::zeroed() };
        let waited = unsafe { libc::wait4(pid, &mut status, 0, &mut usage) };
        if waited != pid {
            return None;
        }
        let raw = usage.ru_maxrss as u64;
        #[cfg(target_os = "macos")]
        {
            Some(raw)
        }
        #[cfg(not(target_os = "macos"))]
        {
            Some(raw.saturating_mul(1024))
        }
    }

    pub fn stop(&mut self) {
        if !self.dead {
            let _ = self.call("shutdown", Value::Null, Duration::from_secs(1));
        }
        self.kill();
    }

    fn mark_dead(&mut self) {
        self.dead = true;
    }

    fn kill(&mut self) {
        self.dead = true;
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for AdapterProcess {
    fn drop(&mut self) {
        if !self.dead {
            let _ = self.child.kill();
            let _ = self.child.wait();
        }
    }
}
