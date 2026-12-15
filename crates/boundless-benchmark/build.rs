use std::path::{Path, PathBuf};
use std::process::Command;

/**
 * Capture the source revision that produced this executable.
 *
 * Build-time discovery means an older binary still reports the revision it was
 * actually compiled from, rather than whatever happens to be checked out when
 * it runs. A missing Git executable or repository is not an error: the result
 * is explicitly marked unknown.
 */
fn main() {
    reread_git_state();

    let commit = git(&["rev-parse", "HEAD"]).unwrap_or_else(|| "unknown".to_owned());
    let object_format = git(&["rev-parse", "--show-object-format"]);
    let branch = git(&["rev-parse", "--abbrev-ref", "HEAD"])
        .filter(|branch| branch != "HEAD")
        .unwrap_or_default();
    let dirty = git_toolkit(&["status", "--porcelain", "--", "."])
        .is_some_and(|status| !status.trim().is_empty());
    let root = git(&["rev-parse", "--show-toplevel"]).unwrap_or_else(|| "unknown".to_owned());

    println!("cargo:rustc-env=BOUNDLESS_BENCHMARK_GIT_COMMIT={commit}");
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_GIT_OBJECT_FORMAT={}",
        object_format.unwrap_or_default()
    );
    println!("cargo:rustc-env=BOUNDLESS_BENCHMARK_GIT_BRANCH={branch}");
    println!("cargo:rustc-env=BOUNDLESS_BENCHMARK_GIT_DIRTY={dirty}");
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_GIT_KNOWN={}",
        commit != "unknown"
    );
    println!("cargo:rustc-env=BOUNDLESS_BENCHMARK_GIT_ROOT={root}");
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_TOOLKIT_FINGERPRINT={}",
        toolkit_fingerprint()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_TARGET={}",
        std::env::var("TARGET").unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_TARGET_FEATURES={}",
        std::env::var("CARGO_CFG_TARGET_FEATURE").unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_PROFILE={}",
        std::env::var("PROFILE").unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_RUSTFLAGS={}",
        std::env::var("CARGO_ENCODED_RUSTFLAGS")
            .or_else(|_| std::env::var("RUSTFLAGS"))
            .unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_CARGO_VERSION={}",
        command_output("cargo", &["-V"]).unwrap_or_default()
    );
    let rustc_identity = command_output("rustc", &["-vV"]).unwrap_or_default();
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_RUSTC_VERSION={}",
        rustc_identity
            .lines()
            .find_map(|line| line.strip_prefix("release: "))
            .unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_RUSTC_HOST={}",
        rustc_identity
            .lines()
            .find_map(|line| line.strip_prefix("host: "))
            .unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_OPT_LEVEL={}",
        std::env::var("OPT_LEVEL").unwrap_or_default()
    );
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_DEBUG={}",
        std::env::var("DEBUG").unwrap_or_default()
    );
    let features: Vec<String> = std::env::vars()
        .filter_map(|(name, _)| name.strip_prefix("CARGO_FEATURE_").map(str::to_owned))
        .collect();
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_FEATURES={}",
        features.join(",")
    );
}

/**
 * Hash the toolkit manifest, build script and Rust sources so reports can
 * distinguish toolkits even when they share a package version.
 */
fn toolkit_fingerprint() -> String {
    let Ok(root) = std::env::var("CARGO_MANIFEST_DIR") else {
        return "unavailable".to_owned();
    };
    let root = PathBuf::from(root);
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for relative in ["Cargo.toml", "build.rs"] {
        hash_path(&root.join(relative), &mut hash);
    }
    hash_directory(&root.join("src"), &mut hash);
    format!("{hash:016x}")
}

fn hash_directory(directory: &Path, hash: &mut u64) {
    let Ok(entries) = std::fs::read_dir(directory) else {
        return;
    };
    let mut entries: Vec<_> = entries.filter_map(Result::ok).collect();
    entries.sort_by_key(|entry| entry.file_name());
    for entry in entries {
        let path = entry.path();
        if path.is_dir() {
            hash_directory(&path, hash);
        } else if path.extension().and_then(|value| value.to_str()) == Some("rs") {
            hash_path(&path, hash);
        }
    }
}

fn hash_path(path: &Path, hash: &mut u64) {
    let Ok(bytes) = std::fs::read(path) else {
        return;
    };
    for byte in bytes {
        *hash ^= u64::from(byte);
        *hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
}

/**
 * Read a short command identity without failing the build when a tool is absent.
 */
fn command_output(program: &str, arguments: &[&str]) -> Option<String> {
    let output = Command::new(program).args(arguments).output().ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8(output.stdout).ok()?;
    Some(text.trim().to_owned())
}

/**
 * Ask Cargo to rebuild when the checked-out revision changes.
 */
fn reread_git_state() {
    let manifest = std::env::var("CARGO_MANIFEST_DIR").unwrap_or_else(|_| ".".to_owned());
    for relative in [
        "../../.git/HEAD",
        "../../.git/index",
        "../../.git/packed-refs",
        "../../.git/refs",
    ] {
        let path = Path::new(&manifest).join(relative);
        if path.exists() {
            println!("cargo:rerun-if-changed={}", path.display());
        }
    }
    for relative in ["Cargo.toml", "build.rs"] {
        let path = Path::new(&manifest).join(relative);
        if path.exists() {
            println!("cargo:rerun-if-changed={}", path.display());
        }
    }
    println!(
        "cargo:rerun-if-changed={}",
        Path::new(&manifest).join("src").display()
    );
}

/**
 * Run one Git query in the workspace and return trimmed standard output.
 */
fn git(arguments: &[&str]) -> Option<String> {
    let manifest = std::env::var("CARGO_MANIFEST_DIR").ok()?;
    let output = Command::new("git")
        .args(arguments)
        .current_dir(Path::new(&manifest).join("../.."))
        .output()
        .ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8(output.stdout).ok()?;
    let trimmed = text.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}

/**
 * Run one Git query limited to this toolkit crate's working tree.
 */
fn git_toolkit(arguments: &[&str]) -> Option<String> {
    let manifest = std::env::var("CARGO_MANIFEST_DIR").ok()?;
    let output = Command::new("git")
        .args(arguments)
        .current_dir(manifest)
        .output()
        .ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8(output.stdout).ok()?;
    let trimmed = text.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}
