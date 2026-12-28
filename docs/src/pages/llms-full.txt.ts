import type { APIRoute } from "astro";
import { guideMarkdown, guideSections } from "../markdown";

export const GET: APIRoute = async () => {
  const guides = (await guideSections()).flatMap(({ guides }) => guides.map(guideMarkdown));
  return new Response(guides.join("\n---\n\n"), {
    headers: { "Content-Type": "text/plain; charset=utf-8" },
  });
};
