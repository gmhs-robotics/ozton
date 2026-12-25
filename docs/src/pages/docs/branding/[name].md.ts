import type { APIRoute, GetStaticPaths } from "astro";
import { getEntry } from "astro:content";

const pages = {
  guide: "branding",
  "design-system": "design-system",
};

export const getStaticPaths = (async () =>
  Promise.all(
    Object.entries(pages).map(async ([name, id]) => {
      const entry = await getEntry("docs", id);
      if (entry?.body === undefined) {
        throw new Error(`Missing Markdown source for ${id}`);
      }
      return {
        params: { name },
        props: { markdown: `# ${entry.data.title}\n\n${entry.body.trim()}\n` },
      };
    }),
  )) satisfies GetStaticPaths;

export const GET: APIRoute = ({ props }) =>
  new Response(props.markdown, {
    headers: { "Content-Type": "text/markdown; charset=utf-8" },
  });
