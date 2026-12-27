# Onshape REST client

`Operation` covers the 305 operations in the public Onshape v17 OpenAPI schema
at revision `1.225.1002124-58fc248d3b99`. Use the operation ID from Glassworks
with `Operation::from_id`, or use the corresponding Rust enum variant.

```rust,no_run
use onshape_api::{OnshapeClient, OnshapeConfig, Operation};

let client = OnshapeClient::new(&OnshapeConfig::from_env()?);
let document: serde_json::Value = Operation::GetDocument
    .request()
    .path("did", "your-document-id")
    .accept("application/json")
    .send(&client)?
    .json()?;
# Ok::<(), onshape_api::Error>(())
```

Use `Request::query` for optional and required query values. Repeat a key for
array values. Use `Request::json` for Serde payloads and `Request::body` for
binary or pre-encoded multipart payloads. `Response` exposes the HTTP status,
headers, and bytes, including conditional download responses.
`Response::json` and `Response::into_success` check the status first.

The client signs requests with Onshape API keys or uses an existing OAuth access
token passed to `with_bearer_token`. The caller manages the OAuth grant and
token refresh. Typed assembly, mass property, and Part Studio feature reads
support the Hub's v10 CAD import workflow, including its synchronous GLB export.
Other operations accept caller-supplied Serde models or raw bodies. The
`ozton-workspace` crate owns the Hub and MCP import workflow.

To refresh the catalog, download the public schema and regenerate the Rust file
from this crate's directory:

```sh
curl --fail --show-error --location https://cad.onshape.com/api/openapi -o /tmp/onshape-openapi.json
node tools/generate-operations.mjs /tmp/onshape-openapi.json > src/operations.rs
cargo check --locked -p onshape-api
```

[Onshape Glassworks API Explorer](https://cad.onshape.com/glassworks/explorer/) ·
[Onshape API key authentication](https://onshape-public.github.io/docs/auth/apikeys/) ·
[Onshape OAuth2](https://onshape-public.github.io/docs/auth/oauth/)
