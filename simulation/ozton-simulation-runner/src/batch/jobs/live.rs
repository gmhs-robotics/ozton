use ozton_simulator::protocol::{CMD_SAMPLE_SCENE, LiveScene};

use super::*;

#[derive(Serialize)]
pub(super) struct Worker {
    pub index: usize,
    pub selection: usize,
    pub route: String,
    pub field: String,
    pub seed: u64,
    pub candidate: usize,
    #[serde(skip)]
    pub frame: Option<Arc<LiveScene>>,
    #[serde(skip)]
    pub watched: Option<Instant>,
    pub seconds: Option<f64>,
    pub pose: Option<[f64; 3]>,
}

pub(crate) struct Monitor<'a> {
    pub cancel: &'a CancellationToken,
    pub binding: Option<&'a Choice>,
    pub parameters: &'a BTreeMap<String, String>,
    pub sample: &'a dyn Fn(TruthSnapshot, Option<Arc<LiveScene>>) -> bool,
}

/// Only request expensive CAD frames while the companion is following this worker.
#[derive(Default)]
pub(crate) struct Sampler(Option<Instant>);

impl Sampler {
    pub fn tick(&mut self, truth: TruthSnapshot, monitor: &Monitor<'_>, stream: &mut impl Write) {
        if self
            .0
            .is_none_or(|t| t.elapsed() >= Duration::from_millis(150))
        {
            self.0 = Some(Instant::now());
            if (monitor.sample)(truth, None) {
                let _ = stream.write_all(&encode_frame(CMD_SAMPLE_SCENE, &[]));
            }
        }
    }
}
