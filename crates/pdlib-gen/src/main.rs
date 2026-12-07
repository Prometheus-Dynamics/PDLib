//! Single-spec binding generator CLI with `--check` drift guard for CI.

mod emit_c;
mod emit_cpp;
mod emit_java;
mod emit_python;
mod spec;

use spec::GeneratedFile;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

fn collect_all() -> Vec<GeneratedFile> {
    let mut files = Vec::new();
    files.extend(emit_c::generate());
    files.extend(emit_cpp::generate());
    files.extend(emit_java::generate());
    files.extend(emit_python::generate());
    files
}

fn workspace_root() -> PathBuf {
    // CARGO_MANIFEST_DIR is `<root>/crates/pdlib-gen`.
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    manifest_dir
        .parent()
        .and_then(Path::parent)
        .map_or_else(|| PathBuf::from("."), Path::to_path_buf)
}

fn main() -> ExitCode {
    let mut check = false;
    let mut root = workspace_root();
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--check" => check = true,
            "--out" => {
                let Some(dir) = args.next() else {
                    eprintln!("pdlib-gen: --out requires a directory");
                    return ExitCode::from(2);
                };
                root = PathBuf::from(dir);
            }
            "-h" | "--help" => {
                println!("Usage: pdlib-gen [--check] [--out <dir>]");
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("pdlib-gen: unknown argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let files = collect_all();
    if check {
        let mut drifted = Vec::new();
        for f in &files {
            let full = root.join(&f.rel_path);
            match std::fs::read_to_string(&full) {
                Ok(existing) if existing == f.content => {}
                Ok(_) => drifted.push(format!("modified: {}", f.rel_path)),
                Err(_) => drifted.push(format!("missing:  {}", f.rel_path)),
            }
        }
        if !drifted.is_empty() {
            eprintln!(
                "pdlib-gen --check FAILED ({} files out of date):",
                drifted.len()
            );
            for line in &drifted {
                eprintln!("  {line}");
            }
            eprintln!("Run `cargo run -p pdlib-gen` to regenerate.");
            return ExitCode::FAILURE;
        }
        println!(
            "pdlib-gen --check OK ({} generated files verified)",
            files.len()
        );
        return ExitCode::SUCCESS;
    }

    for f in &files {
        let full = root.join(&f.rel_path);
        if let Some(parent) = full.parent()
            && let Err(e) = std::fs::create_dir_all(parent)
        {
            eprintln!("pdlib-gen: failed to create {}: {e}", parent.display());
            return ExitCode::FAILURE;
        }
        if let Err(e) = std::fs::write(&full, &f.content) {
            eprintln!("pdlib-gen: failed to write {}: {e}", full.display());
            return ExitCode::FAILURE;
        }
    }
    println!(
        "pdlib-gen: wrote {} files under {}",
        files.len(),
        root.display()
    );
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generator_emits_unique_non_empty_paths() {
        let files = collect_all();
        assert!(files.len() >= 18);
        let mut seen = std::collections::HashSet::new();
        for f in &files {
            assert!(!f.content.is_empty(), "{} is empty", f.rel_path);
            assert!(seen.insert(&f.rel_path), "duplicate path {}", f.rel_path);
        }
    }
}
