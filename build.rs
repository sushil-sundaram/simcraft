//! Embeds the git commit so results can name the exact solver that produced them.
use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let o = Command::new("git").args(args).output().ok()?;
    o.status.success().then(|| String::from_utf8_lossy(&o.stdout).trim().to_string())
}

fn main() {
    for p in ["build.rs", "Cargo.toml", "Cargo.lock", "src"] {
        println!("cargo:rerun-if-changed={p}");
    }
    // a source archive unpacked inside some other repository must not report that repository's commit
    let here = std::env::var("CARGO_MANIFEST_DIR").ok().and_then(|d| std::fs::canonicalize(d).ok());
    let top = git(&["rev-parse", "--show-toplevel"]).and_then(|d| std::fs::canonicalize(d).ok());
    let mut commit = "unknown".to_string();
    if here.is_some() && here == top {
        if let Some(c) = git(&["rev-parse", "--short=12", "HEAD"]) {
            let dirty = git(&["status", "--porcelain", "--untracked-files=no", "--", "src", "Cargo.toml", "Cargo.lock", "build.rs"]).is_none_or(|s| !s.is_empty());
            commit = if dirty { format!("{c}-dirty") } else { c };
        }
        // both change on commit, checkout and staging
        for f in ["logs/HEAD", "index"] {
            if let Some(p) = git(&["rev-parse", "--git-path", f]).filter(|p| std::path::Path::new(p).exists()) {
                println!("cargo:rerun-if-changed={p}");
            }
        }
    }
    println!("cargo:rustc-env=SIMCRAFT_COMMIT={commit}");
}
