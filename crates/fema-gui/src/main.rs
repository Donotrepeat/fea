//! FEMA desktop application — task M4-01.

fn main() -> anyhow::Result<()> {
    if std::env::var_os(fema_pipeline::worker::WORKER_ENV).is_some() {
        std::process::exit(fema_pipeline::worker::run_from_env());
    }
    // Conventions: tracing with the FEMA_LOG env filter, default `info`.
    let filter = tracing_subscriber::EnvFilter::try_from_env("FEMA_LOG")
        .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info"));
    tracing_subscriber::fmt().with_env_filter(filter).init();

    fema_gui::run()
}
