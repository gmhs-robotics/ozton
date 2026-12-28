use super::{commands::Command, *};
use crate::{
    app::{
        feedback::indeterminate_offset,
        jobs::{Job, JobId},
    },
    theme::ui_px,
    ui::{Button, ButtonSize},
};

#[derive(Default)]
pub(super) struct JobBar {
    current: Option<JobId>,
    sample: Option<(Instant, f32)>,
}

impl JobBar {
    pub(super) fn active(&self) -> bool {
        self.current.is_some()
    }

    fn update(&mut self, job: &Job, now: Instant) -> Option<f32> {
        // Exponential smoothing is independent of frame rate. Never blend jobs
        // or carry progress across a new transfer phase with a lower counter.
        let fraction = job.fraction.map(|target| match self.sample {
            Some((last, value)) if self.current == Some(job.id) && target > value => {
                const RESPONSE_SECONDS: f32 = 0.10;
                let elapsed = now.duration_since(last).as_secs_f32();
                target - (target - value) * (-elapsed / RESPONSE_SECONDS).exp()
            }
            _ => target,
        });
        self.sample = fraction.map(|value| (now, value));
        self.current = Some(job.id);
        fraction
    }
}

/// The moving segment indicates activity even when a single compilation
/// unit takes a long time. Only measured progress changes the filled width.
fn progress_bar(fraction: Option<f32>, p: Palette) -> Div {
    let segment = div()
        .absolute()
        .top_0()
        .bottom_0()
        .left(relative(indeterminate_offset()))
        .w(relative(0.32))
        .rounded_full();
    let fill = match fraction {
        Some(f) => div()
            .relative()
            .h_full()
            .rounded_full()
            .w(relative(f))
            .bg(p.accent)
            .child(segment.bg(p.on_action.opacity(0.20))),
        None => segment.bg(p.accent),
    };
    div()
        .relative()
        .w_full()
        .h(ui_px(5.))
        .rounded_full()
        .bg(p.border)
        .overflow_hidden()
        .child(fill)
}

impl Hub {
    pub(super) fn job_bar(&mut self, p: Palette, cx: &Context<Self>) -> Option<Div> {
        let jobs = self.model.jobs();
        if jobs.is_empty() {
            self.jobs = JobBar::default();
            return None;
        }
        let index = jobs
            .iter()
            .position(|job| Some(job.id) == self.jobs.current)
            .unwrap_or(0);
        let job = &jobs[index];
        let next = jobs[(index + 1) % jobs.len()].id;
        let progress = self.jobs.update(job, Instant::now());
        let terminal = matches!(job.id, JobId::Build(_) | JobId::Terminal);
        let mut bar = div()
            .flex()
            .flex_none()
            .items_center()
            .gap_3()
            .px_3()
            .h(ui_px(32.))
            .border_t_1()
            .border_color(p.border)
            .bg(p.panel)
            .text_size(ui_px(12.))
            .text_color(p.text)
            .when(jobs.len() > 1, |el| {
                el.child(
                    Button::Quiet
                        .component_sized("next-job", ButtonSize::Xs, true, p)
                        .compact()
                        .flex_none()
                        .child(format!("Job {} of {} ›", index + 1, jobs.len()))
                        .tooltip("Show next job")
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.jobs = JobBar {
                                current: Some(next),
                                sample: None,
                            };
                            cx.notify();
                        })),
                )
            })
            .child(
                div()
                    .id("job-label")
                    .min_w_0()
                    .truncate()
                    .when(terminal, |el| {
                        el.cursor_pointer()
                            .text_color(p.accent)
                            .on_click(cx.listener(|hub, _, window, cx| {
                                hub.dispatch(Command::RevealTerminal, window, cx);
                            }))
                    })
                    .child(job.label.clone()),
            )
            .child(div().flex_1().min_w_0())
            .child(
                div()
                    .w(ui_px(180.))
                    .min_w(ui_px(48.))
                    .child(progress_bar(progress, p)),
            )
            .when_some(job.fraction, |el, f| {
                el.child(
                    div()
                        .flex_none()
                        .w(ui_px(36.))
                        .text_right()
                        .font_family(crate::theme::mono_font())
                        .child(format!("{}%", (f * 100.).floor() as u32)),
                )
            });
        if let JobId::Build(tab) = job.id {
            bar = bar.child(
                Button::Quiet
                    .component_sized("cancel-active-task", ButtonSize::Xs, true, p)
                    .compact()
                    .flex_none()
                    .child("Cancel")
                    .text_color(p.red)
                    .accessibility_label("Cancel active operation")
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(Command::CancelBuild(tab), window, cx);
                    })),
            );
        }
        Some(bar)
    }
}

#[cfg(test)]
mod tests {
    use super::{Duration, Instant, Job, JobBar, JobId};

    #[test]
    fn progress_eases_without_crossing_jobs_or_upload_phases() {
        let mut bar = JobBar::default();
        let mut job = Job {
            id: JobId::Build(Some(2)),
            label: String::new(),
            fraction: Some(0.25),
        };
        let now = Instant::now();
        assert_eq!(bar.update(&job, now), Some(0.25));
        job.fraction = Some(0.9);
        let later = now + Duration::from_millis(50);
        let value = bar.update(&job, later).unwrap();
        assert!(value > 0.25 && value < 0.9);
        job.id = JobId::Build(None);
        assert_eq!(bar.update(&job, later), Some(0.9));
        job.fraction = Some(0.1);
        assert_eq!(bar.update(&job, later), Some(0.1));
        job.fraction = None;
        assert_eq!(bar.update(&job, later), None);
        job.fraction = Some(0.75);
        assert_eq!(bar.update(&job, later), Some(0.75));
    }
}
