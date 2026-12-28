import type { APIRoute } from "astro";
import { markdownPath, SITE } from "../config";
import { guideSections } from "../markdown";

export const GET: APIRoute = async () => {
  const sections = (await guideSections()).map(({ title, guides }) => {
    const links = guides.map(({ id, data }) =>
      `- [${data.title}](${SITE.url}${markdownPath(id)}): ${data.description}`
    );
    return `## ${title}\n\n${links.join("\n")}`;
  });

  return new Response(
    `# Ozton

> Ozton is a Rust framework for VEX V5 with a desktop Hub, simulator, and iPhone companion.

Choose a Markdown guide below or fetch [all guides](${SITE.url}/llms-full.txt) in one request.

${sections.join("\n\n")}
`,
    { headers: { "Content-Type": "text/plain; charset=utf-8" } },
  );
};
