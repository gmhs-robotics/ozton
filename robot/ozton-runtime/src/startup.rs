//! Application startup and diagnostics lifetime.

use std::{fmt::Display, future::Future, process::ExitCode};

/// Standard fallible initialization result for an Ozton competition robot.
pub type InitResult<T> = Result<T, Box<dyn std::error::Error>>;

/// Git revision and working-tree state captured by the application's build.
/// Use `"unknown"` when building from a source archive without Git information.
#[derive(Debug, Clone, Copy)]
pub struct SourceRevision {
    pub commit: &'static str,
    pub tree: &'static str,
}

/// Build provenance emitted once at startup when diagnostics are enabled.
#[derive(Debug, Clone, Copy)]
pub struct BuildMetadata {
    pub application: &'static str,
    pub version: &'static str,
    pub source: SourceRevision,
    pub ozton: SourceRevision,
    pub compiler: &'static str,
    pub target: &'static str,
    pub profile: &'static str,
    pub configuration: &'static str,
}

impl BuildMetadata {
    #[cfg(feature = "logging")]
    fn record(self) {
        use ozton_diagnostics::serial::{Level, field, row};

        row(
            Level::Info,
            std::time::Duration::ZERO,
            "BUILD",
            format_args!(
                "application={},version={},commit={},tree={},ozton_commit={},ozton_tree={},compiler={},target={},profile={},configuration={}",
                field(self.application),
                field(self.version),
                field(self.source.commit),
                field(self.source.tree),
                field(self.ozton.commit),
                field(self.ozton.tree),
                field(self.compiler),
                field(self.target),
                field(self.profile),
                field(self.configuration),
            ),
        );
    }
}

/// Initialize an application and run its competition runtime. Device construction
/// belongs inside the async block so startup telemetry includes sensor calibration.
/// No application-level panic hook, SD writer, or diagnostic task is needed.
pub async fn run<A: Application, E: Display>(
    initialize: impl Future<Output = Result<A, E>>,
) -> ExitCode {
    run_application(None, initialize).await
}

/// Start the competition application with a provenance row in USB and SD logs.
pub async fn run_with_metadata<A: Application, E: Display>(
    metadata: BuildMetadata,
    initialize: impl Future<Output = Result<A, E>>,
) -> ExitCode {
    run_application(Some(metadata), initialize).await
}

async fn run_application<A: Application, E: Display>(
    metadata: Option<BuildMetadata>,
    initialize: impl Future<Output = Result<A, E>>,
) -> ExitCode {
    let startup = Startup::initialize(metadata);
    match initialize.await {
        Ok(runtime) => {
            startup.ready();
            runtime.compete().await
        }
        Err(error) => {
            crate::log_event!(Error, "startup", "Could not initialize robot ({error})");
            #[cfg(not(feature = "logging"))]
            eprintln!("Could not initialize robot ({error})");
            ExitCode::FAILURE
        }
    }
}

/// A completed competition application returned by the initialization block.
#[allow(async_fn_in_trait)]
pub trait Application {
    async fn compete(self) -> !;
}

impl<R: 'static, E: Display + 'static> Application for crate::Runtime<R, E> {
    async fn compete(self) -> ! {
        crate::Runtime::compete(self).await
    }
}

/// Keeps startup diagnostics alive while the robot initializes and competes.
#[must_use = "keep the startup guard alive through competition"]
pub struct Startup {
    #[cfg(feature = "logging")]
    _writer: Option<vexide::task::Task<()>>,
    #[cfg(feature = "logging")]
    started: Option<std::time::Instant>,
}

impl Startup {
    /// Start diagnostics and record build provenance before initializing any devices.
    pub fn with_metadata(metadata: BuildMetadata) -> Self {
        Self::initialize(Some(metadata))
    }

    fn initialize(metadata: Option<BuildMetadata>) -> Self {
        let startup = Self::begin(metadata.map(|build| build.source.commit));
        #[cfg(feature = "logging")]
        if const { ozton_diagnostics::channel_enabled("BUILD") }
            && let Some(metadata) = metadata
        {
            metadata.record();
        }
        crate::log_event!(Info, "startup", "Initializing robot");
        startup
    }

    /// Record the time spent initializing the robot.
    pub fn ready(&self) {
        #[cfg(feature = "logging")]
        if let Some(started) = self.started {
            crate::log_event!(
                Info,
                "startup",
                "Robot ready in {:.3}s",
                started.elapsed().as_secs_f64()
            );
        }
    }

    pub(crate) fn begin(
        #[cfg_attr(not(feature = "logging"), allow(unused_variables))] commit: Option<&'static str>,
    ) -> Self {
        #[cfg(feature = "logging")]
        {
            let started =
                const { ozton_diagnostics::channel_enabled("EVENT") }.then(std::time::Instant::now);
            ozton_diagnostics::serial::set_clock(vexide::time::user_uptime);
            // Keep the platform panic handler: diagnostics supplement it rather
            // than suppressing its normal display and backtrace behavior.
            static HOOK: std::sync::Once = std::sync::Once::new();
            HOOK.call_once(|| {
                let previous = std::panic::take_hook();
                std::panic::set_hook(Box::new(move |panic| {
                    crate::log_event!(Error, "panic", "{panic}");
                    crate::diagnostics::flush_sd_logging();
                    previous(panic);
                }));
            });
            let writer = crate::diagnostics::start_sd_logging(commit);
            use ozton_diagnostics::serial;
            use ozton_log::Value;
            if const { ozton_diagnostics::channel_enabled("STREAM_CONTEXT") } {
                serial::row_typed(
                    serial::Level::Info,
                    serial::now(),
                    "STREAM_CONTEXT",
                    [("clock", Value::Text(ozton_log::TRACKING_CLOCK))],
                );
            }
            Self {
                _writer: writer,
                started,
            }
        }
        #[cfg(not(feature = "logging"))]
        Self {}
    }
}

impl Drop for Startup {
    fn drop(&mut self) {
        #[cfg(feature = "logging")]
        crate::diagnostics::flush_sd_logging();
    }
}

/// Failures while constructing the competition application.
#[derive(thiserror::Error)]
pub enum StartupError {
    #[error("Invalid drivetrain configuration: {0}")]
    Drive(#[from] ozton_drivetrain::DriveConfigError),
    /// The generated hardware constructor delegates logging to the runtime.
    #[error("invalid chassis footprint or tracking_origin in robot model")]
    InvalidChassis,
    /// An entry point with a manually managed startup guard already logged this failure.
    #[error("Could not initialize robot ({0})")]
    Recorded(String),
}

impl std::fmt::Debug for StartupError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        Display::fmt(self, f)
    }
}

impl StartupError {
    /// Record errors raised by device initialization before logging shuts down.
    pub fn record(error: impl Display) -> Self {
        let message = error.to_string();
        crate::log_event!(Error, "startup", "Could not initialize robot ({message})");
        Self::Recorded(message)
    }
}

impl From<Box<dyn std::error::Error>> for StartupError {
    fn from(error: Box<dyn std::error::Error>) -> Self {
        Self::record(error)
    }
}
