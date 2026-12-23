import type { APIRoute } from "astro";
import { getCollection } from "astro:content";
import { SIDEBAR } from "../config";

export const GET: APIRoute = async () => {
  const docs = await getCollection("docs");
  const sectionBySlug = new Map<string, string>();
  for (const group of SIDEBAR) {
    for (const item of group.items) {
      sectionBySlug.set(item.slug, group.title);
    }
  }

  const items = docs.map((entry) => {
    const slug = entry.id.replace(/\.(md|mdx)$/, "");
    const href = slug === "index" ? "/docs/" : `/docs/${slug}/`;
    const body = (entry.body ?? "")
      .replace(/```[\s\S]*?```/g, " ")
      .replace(/<[^>]+>/g, " ")
      .replace(/[#>*_`|[\]()]/g, " ")
      .replace(/\s+/g, " ")
      .trim()
      .slice(0, 1800);
    return {
      title: entry.data.title,
      description: entry.data.description,
      section: sectionBySlug.get(slug) ?? entry.data.section ?? "Docs",
      href,
      body,
    };
  });

  return new Response(JSON.stringify(items), {
    headers: { "Content-Type": "application/json" },
  });
};
