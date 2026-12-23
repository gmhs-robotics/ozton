use super::*;
fn schema_type(kind: &str) -> &'static str {
    match kind {
        "string" | "optional_string" => "string",
        "integer" | "optional_integer" | "signed_integer" => "integer",
        "boolean" | "optional_boolean" => "boolean",
        "object" => "object",
        _ => "number",
    }
}

pub(super) fn is_optional(kind: &str) -> bool {
    kind.starts_with("optional_")
}

pub(super) fn definitions() -> Vec<Value> {
    tools()
        .map(|(name, tool)| {
            let args = tool.args;
            let properties: serde_json::Map<String, Value> = args
                .iter()
                .map(|(key, kind)| ((*key).into(), json!({"type": schema_type(kind)})))
                .collect();
            let required: Vec<_> = args
                .iter()
                .filter(|(_, kind)| !is_optional(kind))
                .map(|(k, _)| *k)
                .collect();
            json!({
                "name": name,
                "description": tool.description,
                "inputSchema": {
                    "type": "object",
                    "properties": properties,
                    "required": required,
                    "additionalProperties": false
                },
                "annotations": {
                    "readOnlyHint": tool.read_only,
                    "destructiveHint": false
                }
            })
        })
        .collect()
}
