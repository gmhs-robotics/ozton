//! Host simulator only. Resolve the same bindings as the touchscreen, including mirrors.
use std::{io::Write, path::Path};

use super::{Alliance, BoundRoute, Route, Setup, Side};

fn variants<R: 'static, E: 'static>(route: &Route<R, E>) -> impl Iterator<Item = BoundRoute<R, E>> {
    [Setup::Match, Setup::Skills]
        .into_iter()
        .flat_map(move |setup| {
            [Alliance::Blue, Alliance::Red]
                .into_iter()
                .flat_map(move |alliance| {
                    [Side::Right, Side::Left]
                        .into_iter()
                        .filter_map(move |side| route.select(setup, alliance, side))
                })
        })
}

fn describe<R, E>(bound: &BoundRoute<R, E>) -> String {
    let ctx = bound.context;
    format!("{:?}\t{:?}\t{:?}", ctx.setup, ctx.alliance, ctx.side).to_lowercase()
}

fn catalog<R: 'static, E: 'static>(routes: &[Route<R, E>], path: &Path) -> std::io::Result<()> {
    let mut file = std::fs::File::create_new(path)?;
    for route in routes {
        if route.label.contains(['\t', '\n', '\r']) {
            return Err(std::io::ErrorKind::InvalidData.into());
        }
        for bound in variants(route) {
            writeln!(file, "{}\t{}", route.label, describe(&bound))?;
        }
    }
    Ok(())
}

pub(super) fn launch<R: 'static, E: 'static>(routes: &[Route<R, E>]) -> Option<BoundRoute<R, E>> {
    let mut args = std::env::args_os().skip(1);
    match args.next()?.to_str()? {
        "--ozton-catalog" => {
            let ok = args
                .next()
                .is_some_and(|path| catalog(routes, Path::new(&path)).is_ok());
            std::process::exit(i32::from(!ok));
        }
        "--ozton-route" => {
            let label = args.next().unwrap_or_default();
            let choice = args.next().unwrap_or_default();
            let mut matches = routes.iter().filter(|r| label == r.label);
            if let Some(route) = matches.next()
                && matches.next().is_none()
                && let Some(bound) = variants(route).find(|b| choice == describe(b).as_str())
            {
                return Some(bound);
            }
            eprintln!("Unknown, ambiguous or unsupported simulation route {label:?} ({choice:?})");
            std::process::exit(2);
        }
        _ => None,
    }
}
