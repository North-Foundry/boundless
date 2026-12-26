use crate::arguments::SimulationArguments;
use boundless_cnc::{Axis, Configuration, Controller, Limits, Mode, MotionConfig};
use boundless_sim::{VirtualBus, trace::Trace};
use std::{
    error::Error,
    fs,
    io::BufWriter,
    sync::{Arc, OnceLock},
    time::{Duration, Instant},
};

type Failure = Box<dyn Error>;

/**
 * The bus exclusively owns the recording until teardown. Move the buffers
 * back once, after cyclic work ends, even when execution fails.
 */
struct Recording {
    trace: Option<Trace>,
    destination: Arc<OnceLock<Trace>>,
}

impl Drop for Recording {
    /**
     * Publish at teardown to the sole reader, which waits for worker join.
     */
    fn drop(&mut self) {
        if let Some(trace) = self.trace.take() {
            let _ = self.destination.set(trace);
        }
    }
}

impl Recording {
    /**
     * Install the observer before starting the worker.
     */
    fn attach(mut self, bus: VirtualBus) -> VirtualBus {
        bus.with_observer(move |id, commands, feedback| {
            if let Some(trace) = self.trace.as_mut() {
                trace.record(id, commands, feedback);
            }
        })
    }
}

/**
 * Compile and start through the configured production runtime. The deadline
 * covers execution. Shutdown may take additional time for controlled braking.
 */
fn run(controller: &Controller, source: String, timeout: Duration) -> Result<(), Failure> {
    let program = controller
        .compile(source)
        .map_err(|error| format!("compilation failed: {error}"))?;
    controller.download_auto("user/program.nc".into(), program)?;
    controller.mode(Mode::Auto)?;
    let start = Instant::now();
    controller.start()?;
    let registry = controller.registry();
    loop {
        let state = registry.read("/cnc/execution")?;
        if start.elapsed() >= timeout {
            return Err("execution timed out".into());
        }
        if state == "completed" {
            return Ok(());
        }
        if state != "running" {
            return Err(format!("execution ended unexpectedly: {state}").into());
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Run one standard program and export only after successful shutdown.
 */
pub fn execute(settings: SimulationArguments) -> Result<String, Failure> {
    let source = fs::read_to_string(&settings.program)?;
    if let Some(output) = &settings.output
        && output.try_exists()?
        && output.canonicalize()? == settings.program.canonicalize()?
    {
        return Err("trace destination must differ from the input program".into());
    }
    let configuration = Configuration {
        id: "virtual".into(),
        axes: settings
            .axes
            .iter()
            .map(|id| Axis {
                id: id.clone(),
                initial: 0.,
            })
            .collect(),
        limits: Limits {
            velocity: 100.,
            acceleration: 1000.,
            jerk: 10000.,
            cycle: settings.cycle,
        },
    };
    // Include a second of startup and shutdown exchanges in the fixed budget.
    let capacity = usize::try_from(
        (settings.timeout.as_nanos() + 1_000_000_000).div_ceil(settings.cycle.as_nanos()),
    )?;
    let destination = Arc::new(OnceLock::new());
    let recording = Recording {
        trace: Some(Trace::new(settings.axes.len(), capacity)?),
        destination: destination.clone(),
    };
    let bus = recording.attach(VirtualBus::default());
    let controller = Controller::builder(configuration, bus, MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .build()?;
    let outcome = run(&controller, source, settings.timeout);
    let shutdown = controller.try_shutdown();
    outcome?;
    shutdown?;
    let trace = destination.get().ok_or("worker did not return the trace")?;
    if trace.rejected() {
        return Err("trace capacity exceeded or invalid exchange".into());
    }
    let last = trace
        .exchanges()
        .next_back()
        .ok_or("no successful exchange")?;
    if let Some(path) = settings.output {
        let parent = path
            .parent()
            .filter(|dir| !dir.as_os_str().is_empty())
            .unwrap_or_else(|| std::path::Path::new("."));
        fs::create_dir_all(parent)?;
        let mut file = tempfile::NamedTempFile::new_in(parent)?;
        trace.write_csv(BufWriter::new(&mut file), &settings.axes, settings.cycle)?;
        if settings.overwrite {
            file.persist(path)?;
        } else {
            file.persist_noclobber(path)?;
        }
    }
    let position = settings
        .axes
        .iter()
        .zip(last.feedback)
        .map(|(axis, feedback)| format!("{axis}={}", feedback.position))
        .collect::<Vec<_>>()
        .join(" ");
    Ok(format!(
        "completed: {position} mm ({} exchanges, logical cycle {} ms)",
        trace.exchanges().len(),
        settings.cycle.as_millis()
    ))
}
