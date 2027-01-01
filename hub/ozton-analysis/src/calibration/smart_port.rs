use ozton_robot::{calibration::LinkFit, DeviceKind};

use super::{Data, FitContext, Report, Run};

pub(super) fn links(context: &FitContext<'_>, report: &mut Report) {
    context.devices(
        report,
        |kind| kind != DeviceKind::Radio,
        |device, profile, lines| {
            if let Some(link) = context.data.smart_port(device.port, device.kind, lines) {
                profile.smart_ports.insert(device.port, link);
            }
        },
    );
}

#[derive(Default)]
struct Receipts {
    delays: Vec<u32>,
    missing: u64,
    sent: u64,
}

impl Receipts {
    fn collect(runs: &[&Run], port: u8) -> Self {
        let mut receipts = Self::default();
        for run in runs {
            // A dropped log row is indistinguishable from packet loss.
            let complete = run.samples("TELEMETRY_GAP", None).next().is_none();
            let mut previous: Option<u32> = None;
            for row in run.samples("SMART_PORT", Some(port)) {
                if let Some((sample, delivery)) = row
                    .num("sample_us")
                    .zip(row.num("delivery_us"))
                    .filter(|&(sample, delivery)| sample >= 0. && delivery >= sample)
                {
                    let delay = ((delivery - sample) / 1000.).round();
                    if delay <= f64::from(u32::MAX) {
                        receipts.delays.push(delay as u32);
                    }
                }
                let sequence = row
                    .num("packet_sequence")
                    .filter(|number| {
                        number.fract() == 0. && (0.0..=f64::from(u32::MAX)).contains(number)
                    })
                    .map(|number| number as u32);
                if let Some((last, next)) = previous
                    .zip(sequence)
                    .filter(|(last, next)| complete && next > last)
                {
                    let sent = u64::from(next - last);
                    receipts.sent += sent;
                    receipts.missing += sent - 1;
                }
                previous = sequence;
            }
        }
        receipts
    }

    fn timing(&self) -> Option<(u32, u32)> {
        if self.delays.len() < 2 {
            return None;
        }
        // The link adds a discrete uniform delay from zero through jitter_ms.
        let minimum = *self.delays.iter().min()?;
        Some((minimum, *self.delays.iter().max()? - minimum))
    }

    fn loss(&self) -> Option<f64> {
        (self.sent > 0).then_some(self.missing as f64 / self.sent as f64)
    }
}

impl Data<'_> {
    pub(super) fn smart_port(
        &self,
        port: u8,
        kind: DeviceKind,
        lines: &mut Vec<String>,
    ) -> Option<LinkFit> {
        let train = Receipts::collect(&self.train, port);
        let test = Receipts::collect(&self.test, port);
        let mut fit = LinkFit {
            kind,
            latency_ms: None,
            jitter_ms: None,
            loss_probability: None,
        };
        match (train.timing(), test.timing()) {
            (Some((latency, jitter)), Some((minimum, spread))) => {
                // Compare both endpoints with the same zero-delay baseline.
                let difference = latency.abs_diff(minimum) as u64 + (latency + jitter).abs_diff(minimum + spread) as u64;
                if difference == 0 || difference < u64::from(minimum) * 2 + u64::from(spread) {
                    fit.latency_ms = Some(latency);
                    fit.jitter_ms = Some(jitter);
                    lines.push(format!("Smart Port · {latency} ms latency + 0–{jitter} ms jitter"));
                } else {
                    lines.push("Skipped latency and jitter · delay range disagrees with holdout.".into());
                }
            }
            _ => lines.push("Skipped latency and jitter · need paired sample and receipt times on one clock in both runs.".into()),
        }
        match (train.loss(), test.loss()) {
            (Some(loss), Some(held)) if (loss - held).abs() < held || loss == held => {
                fit.loss_probability = Some(loss);
                lines.push(format!("Smart Port · {:.2}% loss across {} transmissions", loss * 100., train.sent));
            }
            (Some(_), Some(_)) => lines.push("Skipped packet loss · source sequence gaps disagree with holdout.".into()),
            _ => lines.push("Skipped packet loss · need source counters and gap-free receipt logging in both runs.".into()),
        }
        (fit.latency_ms.is_some() || fit.loss_probability.is_some()).then_some(fit)
    }
}
