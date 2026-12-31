use std::collections::VecDeque;

use live::Worker;
use ozton_simulator::protocol::LiveScene;

use super::*;

static HISTORY: Mutex<VecDeque<Arc<Job>>> = Mutex::new(VecDeque::new());
const RECENT: usize = 8;
const MAX_PENDING: usize = 32;

pub(super) struct Job {
    pub id: String,
    pub root: PathBuf,
    pub cancel: CancellationToken,
    pub data: Mutex<Data>,
}
#[derive(Default)]
pub(super) struct Data {
    pub state: &'static str,
    pub label: String,
    pub kind: &'static str,
    pub total: usize,
    pub start: Option<(Instant, u128)>,
    pub error: Option<String>,
    pub finished: bool,
    pub workers: BTreeMap<usize, Worker>,
    pub results: results::Results,
}

impl Job {
    pub fn register(plan: &Plan) -> Result<Arc<Self>, RunError> {
        let root = plan.cfg.project_root.canonicalize()?;
        let mut history = HISTORY.lock().unwrap();
        if history.iter().filter(|j| j.active()).count() >= MAX_PENDING {
            return Err(RunError::Sim("Simulation queue is full".into()));
        }
        let job = Arc::new(Self {
            root,
            id: rollout::next_unique_tag().to_string(),
            cancel: CancellationToken::new(),
            data: Mutex::new(Data {
                state: "queued",
                label: plan.label.clone(),
                kind: plan.kind,
                total: plan.total(),
                ..Default::default()
            }),
        });
        history.push_front(job.clone());
        Ok(job)
    }
    fn active(&self) -> bool {
        !self.data.lock().unwrap().finished
    }
    pub fn finish(&self, error: Option<String>) {
        {
            let mut d = self.data.lock().unwrap();
            d.workers.clear();
            d.finished = true;
            d.state = if self.cancel.is_cancelled() {
                "cancelled"
            } else if error.is_some() {
                "failed"
            } else {
                "completed"
            };
            if !self.cancel.is_cancelled() {
                d.error = error.map(|e| e.chars().take(1024).collect());
            }
        }
        let mut count = 0;
        let mut history = HISTORY.lock().unwrap();
        if let Some(i) = history.iter().position(|j| j.id == self.id)
            && let Some(finished) = history.remove(i)
        {
            history.push_front(finished);
        }
        history.retain(|j| {
            if j.active() {
                return true;
            }
            count += 1;
            count <= RECENT
        });
    }

    fn view(&self, full: bool) -> Value {
        let d = self.data.lock().unwrap();
        let done = d.results.runs.len();
        let eta = d
            .start
            .filter(|_| done > 0 && d.state == "running")
            .map(|(t, _)| t.elapsed().as_secs_f64() * (d.total - done) as f64 / done as f64);
        let mut view = json!({
            "id": self.id, "label": d.label, "kind": d.kind, "state": d.state,
            "completed": done, "total": d.total, "started_at_unix_ms": d.start.map(|(_,s)|s),
            "active_workers": d.workers.len(), "eta_s": eta, "last_error": d.error,
            "passed": d.results.passed, "failed": d.results.failed,
            "best_summary": d.results.best(),
            "cancelling": self.cancel.is_cancelled() && d.state == "running"
        });
        if let Some(readiness) = d.results.readiness {
            view["readiness"] = json!(readiness);
        }
        if full {
            view["workers"] = json!(d.workers.values().collect::<Vec<_>>());
            d.results.detail(&mut view);
        }
        view
    }
}

fn find(id: &str, root: Option<&Path>) -> Option<Arc<Job>> {
    HISTORY
        .lock()
        .unwrap()
        .iter()
        .find(|j| j.id == id && root.is_none_or(|p| p == j.root))
        .cloned()
}

pub fn list(root: Option<&Path>, full: bool) -> Vec<Value> {
    let jobs = HISTORY.lock().unwrap().clone();
    jobs.iter()
        .filter(|j| root.is_none_or(|p| p == j.root))
        .map(|j| j.view(full))
        .collect()
}

pub fn status(id: &str, root: Option<&Path>) -> Option<Value> {
    Some(find(id, root)?.view(true))
}

pub fn cancel(id: &str) -> Option<Value> {
    cancel_scoped(id, None)
}

pub fn cancel_scoped(id: &str, root: Option<&Path>) -> Option<Value> {
    let job = find(id, root)?;
    {
        let mut d = job.data.lock().unwrap();
        if matches!(d.state, "queued" | "running") {
            job.cancel.cancel();
            if d.state == "queued" {
                d.state = "cancelled";
            }
        }
    }
    Some(job.view(false))
}

pub fn watch(root: &Path, id: &str, index: usize) -> Option<Arc<LiveScene>> {
    let job = find(id, Some(root))?;
    let mut d = job.data.lock().unwrap();
    let worker = d.workers.get_mut(&index)?;
    worker.watched = Some(Instant::now());
    worker.frame.clone()
}
