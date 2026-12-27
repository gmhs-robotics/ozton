// Usage: node tools/generate-operations.mjs /path/to/openapi.json > src/operations.rs
import { readFileSync } from "node:fs";

const schema = JSON.parse(readFileSync(process.argv[2], "utf8"));
const version = new URL(schema.servers[0].url).pathname.match(/^\/api\/v(\d+)$/)?.[1];
if (!version) throw new Error("Expected a versioned Onshape REST server");

const operations = [];
const names = new Set();
for (const [path, item] of Object.entries(schema.paths)) {
  for (const [method, operation] of Object.entries(item)) {
    if (!["get", "post", "delete", "put", "patch", "head", "options", "trace"].includes(method)) continue;
    const { operationId, requestBody } = operation;
    const name = operationId?.replaceAll("_", "").replace(/^./, (letter) => letter.toUpperCase());
    if (!/^[A-Z][a-zA-Z0-9]*$/.test(name ?? "") || names.has(name)) {
      throw new Error(`Invalid or duplicate operation ID: ${operationId}`);
    }
    names.add(name);
    const parameters = [...(item.parameters ?? []), ...(operation.parameters ?? [])];
    if (parameters.some((parameter) => !["path", "query", "header"].includes(parameter.in)
        || parameter.style !== undefined || parameter.explode !== undefined)) {
      throw new Error(`Unsupported parameter encoding: ${operationId}`);
    }
    const required = (location) => parameters
      .filter((parameter) => parameter.in === location && parameter.required)
      .map((parameter) => parameter.name);
    operations.push({
      name, operationId, method: method.toUpperCase(), path,
      query: required("query"), headers: required("header"),
      body: !!requestBody?.required,
    });
  }
}
operations.sort((left, right) => left.name < right.name ? -1 : +(left.name > right.name));
const quote = JSON.stringify;
const list = (items) => `&[${items.map((item) => quote(item)).join(", ")}]`;
console.log(`// Generated from https://cad.onshape.com/api/openapi by tools/generate-operations.mjs.
// Source schema is distributed under Apache-2.0.
use crate::operation::define_operations;

pub const API_VERSION: u16 = ${version};
pub const SCHEMA_VERSION: &str = ${quote(schema.info.version)};

define_operations! {`);
for (const {name, operationId, method, path, query, headers, body} of operations) {
  console.log(`    ${name} => (${quote(operationId)}, ${quote(method)}, ${quote(path)}, ${list(query)}, ${list(headers)}, ${body}),`);
}
console.log("}");
