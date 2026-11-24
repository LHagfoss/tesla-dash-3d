use clap::{Parser, Subcommand};

#[derive(Parser)]
#[command(
    version,
    about = "Process Tesla dashcam drives into replayable 3D scenes"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Group a folder of dashcam clips into a drive and parse its telemetry
    Ingest { folder: std::path::PathBuf },
    /// Print a summary of an ingested drive
    Info { drive: std::path::PathBuf },
}

fn main() -> anyhow::Result<()> {
    match Cli::parse().command {
        Command::Ingest { .. } | Command::Info { .. } => {
            anyhow::bail!("not implemented yet (milestone M1)")
        }
    }
}
