import type { APIRoute } from "astro";
import { guideMarkdown, guideSections } from "../markdown";

export const GET: APIRoute = async () => {
  const sections = await guideSections();
  const items = sections.flatMap(({ title, guides }) =>
    guides.map((entry) => ({
      title: entry.data.title,
      description: entry.data.description,
      section: title,
      href: entry.id === "index" ? "/docs/" : `/docs/${entry.id}/`,
      body: guideMarkdown(entry)
        .replace(/\]\([^)]+\)/g, "]")
        .replace(/\s+/g, " ")
        .trim(),
    }))
  );

  return new Response(JSON.stringify(items), {
    headers: { "Content-Type": "application/json" },
  });
};
