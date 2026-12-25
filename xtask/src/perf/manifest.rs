//! Adapter registry: manifests, pinned kernel checkouts and isolated adapter builds.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};

use crate::corpus_common::{ensure_checkout as fetch_checkout, git, repo_root};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct KernelManifest {
    pub id: String,
    pub name: String,
    pub upstream: String,
    pub pin: String,
    pub license: String,
    #[serde(default = "default_enabled")]
    pub enabled: bool,
    #[serde(default)]
    pub local: bool,
    pub workspace: String,
    #[serde(default)]
    pub toolchain: String,
    #[serde(default = "default_profile")]
    pub profile: String,
    #[serde(default)]
    pub features: Vec<String>,
    #[serde(default)]
    pub rustflags: Vec<String>,
    #[serde(default)]
    pub unset_env: Vec<String>,
    #[serde(default)]
    pub sparse: Vec<String>,
}

fn default_enabled() -> bool {
    true
}

fn default_profile() -> String {
    "release".to_string()
}

#[derive(Clone, Debug)]
pub struct Kernel {
    pub manifest: KernelManifest,
    pub dir: PathBuf,
    pub manifest_path: PathBuf,
}

pub fn short_pin(pin: &str) -> &str {
    &pin[..pin.len().min(12)]
}

pub fn pin_matches(expected: &str, head: &str) -> bool {
    head.starts_with(expected) || expected.starts_with(head)
}

pub fn adapters_root() -> PathBuf {
    repo_root().join("perf/adapters")
}

pub fn vendor_dir(id: &str) -> PathBuf {
    repo_root().join("temp/perf/vendor").join(id)
}

pub fn target_dir(id: &str) -> PathBuf {
    repo_root().join("temp/perf/target").join(id)
}

pub fn binary_path(kernel: &Kernel) -> PathBuf {
    let profile_dir = if kernel.manifest.profile == "dev" {
        "debug"
    } else {
        kernel.manifest.profile.as_str()
    };
    let name = if cfg!(windows) {
        "adapter.exe"
    } else {
        "adapter"
    };
    target_dir(&kernel.manifest.id)
        .join(profile_dir)
        .join("examples")
        .join(name)
}

pub fn discover() -> Result<Vec<Kernel>, String> {
    let root = adapters_root();
    let entries =
        fs::read_dir(&root).map_err(|e| format!("cannot read {}: {e}", root.display()))?;
    let mut kernels = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|e| e.to_string())?;
        let dir = entry.path();
        if !dir.is_dir() {
            continue;
        }
        let manifest_path = dir.join("kernel.toml");
        if !manifest_path.is_file() {
            continue;
        }
        let text = fs::read_to_string(&manifest_path)
            .map_err(|e| format!("cannot read {}: {e}", manifest_path.display()))?;
        let manifest: KernelManifest =
            toml::from_str(&text).map_err(|e| format!("bad {}: {e}", manifest_path.display()))?;
        if manifest.id.is_empty() {
            return Err(format!("{}: empty kernel id", manifest_path.display()));
        }
        kernels.push(Kernel {
            manifest,
            dir,
            manifest_path,
        });
    }
    kernels.sort_by(|a, b| a.manifest.id.cmp(&b.manifest.id));
    Ok(kernels)
}

pub fn select(all: &[Kernel], ids: &[String]) -> Result<Vec<Kernel>, String> {
    let mut out = Vec::new();
    for id in ids {
        let kernel = all
            .iter()
            .find(|k| k.manifest.id == *id)
            .ok_or_else(|| format!("unknown kernel {id}"))?;
        out.push(kernel.clone());
    }
    Ok(out)
}

pub fn sparse_patterns(manifest: &KernelManifest) -> Vec<String> {
    if !manifest.sparse.is_empty() {
        return manifest.sparse.clone();
    }
    vec![
        "/Cargo.toml".to_string(),
        "/build.rs".to_string(),
        "/src/**".to_string(),
        "/crates/**".to_string(),
    ]
}

pub fn ensure_checkout(
    dest: &Path,
    manifest: &KernelManifest,
    sparse: &[String],
) -> Result<String, String> {
    let commit = fetch_checkout(dest, &manifest.upstream, &manifest.pin, sparse)?;
    if !pin_matches(&manifest.pin, &commit) {
        return Err(format!(
            "{}: checked out {commit}, manifest pins {}",
            manifest.id, manifest.pin
        ));
    }
    Ok(commit)
}

pub fn git_head(dir: &Path) -> Result<String, String> {
    git(dir, &["rev-parse", "HEAD"])
}

pub fn build(kernel: &Kernel) -> Result<PathBuf, String> {
    let vendor = vendor_dir(&kernel.manifest.id);
    if !kernel.manifest.local && !vendor.exists() {
        return Err(format!(
            "vendor source missing for {} ({}); run `cargo xtask perf fetch --id {}`",
            kernel.manifest.id,
            vendor.display(),
            kernel.manifest.id
        ));
    }
    let target = target_dir(&kernel.manifest.id);
    fs::create_dir_all(&target).map_err(|e| format!("cannot create {}: {e}", target.display()))?;
    let cargo_manifest = kernel.dir.join("Cargo.toml");
    if !cargo_manifest.is_file() {
        return Err(format!(
            "adapter manifest missing: {}",
            cargo_manifest.display()
        ));
    }
    let lock = kernel.dir.join("Cargo.lock");
    let mut args: Vec<String> = vec![
        "build".into(),
        "--manifest-path".into(),
        cargo_manifest.to_string_lossy().into_owned(),
        "--example".into(),
        "adapter".into(),
        "--profile".into(),
        kernel.manifest.profile.clone(),
    ];
    if !kernel.manifest.features.is_empty() {
        args.push("--features".into());
        args.push(kernel.manifest.features.join(","));
    }
    if lock.is_file() {
        args.push("--locked".into());
    }
    let toolchain_arg = if kernel.manifest.toolchain.is_empty() {
        None
    } else {
        Some(format!("+{}", kernel.manifest.toolchain))
    };
    println!(
        "building {}: cargo {} {}",
        kernel.manifest.id,
        toolchain_arg.as_deref().unwrap_or(""),
        args.join(" ")
    );
    let mut command = Command::new("cargo");
    if let Some(arg) = toolchain_arg {
        command.arg(arg);
    }
    command
        .args(&args)
        .env("CARGO_TARGET_DIR", &target)
        .env_remove("RUSTFLAGS");
    if !kernel.manifest.rustflags.is_empty() {
        command.env("RUSTFLAGS", kernel.manifest.rustflags.join(" "));
    }
    for name in &kernel.manifest.unset_env {
        command.env_remove(name);
    }
    let status = command
        .status()
        .map_err(|e| format!("failed to run cargo for {}: {e}", kernel.manifest.id))?;
    if !status.success() {
        return Err(format!("cargo build failed for {}", kernel.manifest.id));
    }
    let binary = binary_path(kernel);
    if !binary.is_file() {
        return Err(format!(
            "adapter binary missing after build: {}",
            binary.display()
        ));
    }
    Ok(binary)
}
