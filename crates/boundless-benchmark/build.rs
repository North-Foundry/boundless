use std::path::Path;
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
    let dirty = git(&["status", "--porcelain"]).is_some_and(|status| !status.trim().is_empty());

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
    let features: Vec<String> = std::env::vars()
        .filter_map(|(name, _)| name.strip_prefix("CARGO_FEATURE_").map(str::to_owned))
        .collect();
    println!(
        "cargo:rustc-env=BOUNDLESS_BENCHMARK_FEATURES={}",
        features.join(",")
    );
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
