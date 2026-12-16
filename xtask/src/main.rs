use std::env;
use std::process::{Command, ExitStatus};

fn main() {
    // Collect the arguments passed to xtask (eg "ci" or "check-msrv")
    let args: Vec<String> = env::args().collect();
    let command = args.get(1).map(|s| s.as_str()).unwrap_or("ci");

    match command {
        "ci" => run_ci_pipeline(),
        "check-msrv" => run_msrv_check(),
        "check-esp32s3" => run_check_esp32s3(),
        _ => {
            eprintln!("❌ Unknown xtask command: '{}'", command);
            eprintln!("Available commands: ci, check-msrv, check-esp32s3");
            std::process::exit(1);
        }
    }
}

fn run_check_esp32s3() {
    println!("🚀 Running: cargo +esp check --release --target xtensa-esp32s3-none-elf");

    let status = Command::new("cargo")
        .args([
            "+esp",
            "check",
            "--release",
            "--target",
            "xtensa-esp32s3-none-elf",
            "--no-default-features",
            "--features",
            "esp32s3",
            "-Z",
            "build-std=core",
        ])
        .status();

    check_status(status, "check-esp32s3");
    println!("✅ ESP32S3 check passed!");
}

fn run_ci_pipeline() {
    let tasks: &[(&str, &[&str])] = &[
        ("fmt", &["--check"]),
        ("clippy", &["--all-targets", "--", "-D", "warnings"]),
        ("check", &["--no-default-features", "--features", "vqm"]),
        ("check", &["--no-default-features", "--features", "vqm, serde"]),
        ("check", &["--no-default-features", "--features", "vqm, postcard"]),
        ("check", &["--no-default-features", "--features", "vqm, sequential-storage"]),
        ("check", &["--no-default-features", "--features", "vqm, libm, serde, postcard"]),
        ("check", &["--no-default-features", "--features", "nalgebra"]),
        ("check", &["--no-default-features", "--features", "nalgebra, libm, serde, postcard"]),
        ("test", &["--no-default-features", "--features", "std, vqm"]),
        ("test", &["--no-default-features", "--features", "std, vqm, serde"]),
        ("test", &["--no-default-features", "--features", "std, vqm, postcard"]),
        ("test", &["--no-default-features", "--features", "std, vqm, sequential-storage"]),
        ("test", &["--no-default-features", "--features", "std, nalgebra,"]),
        ("test", &["--no-default-features", "--features", "std, nalgebra, serde, postcard"]),
        ("doc", &["--no-deps"]),
        ("publish", &["--dry-run"]),
    ];

    for (subcommand, args) in tasks {
        println!("🚀 Running: cargo {} {}", subcommand, args.join(" "));
        let status = Command::new("cargo").arg(subcommand).args(*args).status();
        check_status(status, subcommand);
    }
    println!("✅ Local CI pipeline completed successfully!");
}

fn run_msrv_check() {
    println!("🚀 Running: cargo +1.89.0 check --lib --features serde");

    // We invoke cargo, passing the toolchain string as the very first argument
    let status = Command::new("cargo").arg("+1.89.0").arg("check").arg("--lib").arg("--features").arg("serde").status();

    check_status(status, "check-msrv");
    println!("✅ MSRV 1.89 check passed!");
}

fn check_status(status: Result<ExitStatus, std::io::Error>, name: &str) {
    match status {
        Ok(s) if s.success() => {}
        Ok(s) => {
            eprintln!("❌ Error: '{}' failed.", name);
            std::process::exit(s.code().unwrap_or(1));
        }
        Err(e) => {
            eprintln!("Fatal error: Could not invoke command for '{}': {}", name, e);
            std::process::exit(1);
        }
    }
}
