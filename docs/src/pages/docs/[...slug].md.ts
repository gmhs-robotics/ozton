import type { APIRoute, GetStaticPaths } from "astro";
import { getCollection } from "astro:content";
import { guideMarkdown } from "../../markdown";

const aliases: Record<string, string> = {
  branding: "branding/guide",
  "design-system": "branding/design-system",
};

export const getStaticPaths = (async () => {
  const docs = await getCollection("docs");
  return docs.flatMap((entry) => {
    const markdown = guideMarkdown(entry);
    const alias = aliases[entry.id];
    return (alias ? [entry.id, alias] : [entry.id]).map((slug) => ({
      params: { slug },
      props: { markdown },
    }));
  });
}) satisfies GetStaticPaths;

export const GET: APIRoute = ({ props }) =>
  new Response(props.markdown, {
    headers: { "Content-Type": "text/markdown; charset=utf-8" },
  });
