import type { APIRoute } from "astro";
import { SITE } from "../config";

export const GET: APIRoute = () =>
  new Response(
    `# Ozton

> Ozton is a Rust robotics framework for VEX V5 with a desktop Hub, simulator, and iOS companion.

## Branding

- [Brand guide](${SITE.url}/docs/branding/guide.md): Logo downloads, artwork usage, and reading paths by task.
- [Design specification](${SITE.url}/docs/branding/design-system.md): Exact palette values, typography, component measurements, desktop and iOS behavior, and acceptance checks.

## Documentation

- [Documentation home](${SITE.url}/docs/): Guides for firmware, Hub, simulation, and iOS.
`,
    { headers: { "Content-Type": "text/plain; charset=utf-8" } },
  );
