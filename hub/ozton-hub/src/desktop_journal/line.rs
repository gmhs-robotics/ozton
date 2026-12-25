#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LineKind {
    Info,
    Build,
    Success,
    Warning,
    Error,
}

pub(crate) fn classify_line(line: &str) -> LineKind {
    let (source, level, body) = parse_header(line);
    if level == "ERROR" || level == "STDERR" {
        return LineKind::Error;
    }
    let body_lower = body.trim_start().to_ascii_lowercase();
    if body_lower.starts_with("error:")
        || body_lower.starts_with("error[")
        || body_lower.starts_with("caused by:")
        || body_lower.starts_with("thread '")
        || (body_lower.starts_with("process exited:")
            && !body_lower.contains("exit status: 0")
            && !body_lower.contains("exit code: 0"))
    {
        return LineKind::Error;
    }
    if level == "WARN" || body_lower.starts_with("warning:") || body_lower.starts_with("warning[") {
        return LineKind::Warning;
    }
    if body_lower.starts_with("completed ")
        || body_lower.starts_with("staged ")
        || body_lower.starts_with("finished ")
        || body_lower.starts_with("process exited: exit status: 0")
        || body_lower.starts_with("process exited: exit code: 0")
    {
        return LineKind::Success;
    }
    if matches!(
        source,
        "build" | "upload" | "run" | "build+upload" | "terminal"
    ) {
        return LineKind::Build;
    }
    LineKind::Info
}

pub(crate) fn parse_header(line: &str) -> (&str, &str, &str) {
    let Some(rest) = line.strip_prefix('[') else {
        return ("", "", line);
    };
    let Some((source, after)) = rest.split_once("] ") else {
        return ("", "", line);
    };
    let Some((level, body)) = after.split_once(' ') else {
        return (source, after, "");
    };
    (source, level, body)
}
