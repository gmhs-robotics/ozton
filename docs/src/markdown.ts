import example from "../../examples/drivetrain-28002a/src/main.rs?raw";
import { getCollection, type CollectionEntry } from "astro:content";
import type { RootContent } from "mdast";
import remarkGfm from "remark-gfm";
import remarkMdx from "remark-mdx";
import remarkParse from "remark-parse";
import remarkStringify from "remark-stringify";
import { unified } from "unified";
import { SKIP, visit } from "unist-util-visit";
import { flatSidebar, markdownPath, SIDEBAR, SITE } from "./config";
import { introCards } from "./intro-cards";

const markdown = unified().use(remarkParse).use(remarkGfm);
const mdx = markdown().use(remarkMdx);
const writer = unified()
  .use(remarkGfm, { tablePipeAlign: false })
  .use(remarkStringify, { bullet: "-", fences: true });
const destinations = new Map(flatSidebar().map(({ href, slug }) => [href, markdownPath(slug)]));

// Keep the index and the single-file export in the same order as the website.
export async function guideSections() {
  const entries = new Map((await getCollection("docs")).map((entry) => [entry.id, entry]));
  const sections = SIDEBAR.map(({ title, items }) => ({
    title,
    guides: items.map(({ slug }) => {
      const guide = entries.get(slug);
      if (!guide) throw new Error(`Missing or duplicate docs sidebar entry: ${slug}`);
      entries.delete(slug);
      return guide;
    }),
  }));
  if (entries.size) throw new Error(`Add guides to SIDEBAR: ${[...entries.keys()].join(", ")}`);
  return sections;
}

function absoluteLink(href: string, slug: string) {
  const url = new URL(href, SITE.url + markdownPath(slug));
  if (url.origin === SITE.url) {
    url.pathname = destinations.get(url.pathname) ?? url.pathname;
  }
  return url.href;
}

// Convert the components used in guides without evaluating MDX expressions.
function blocks(node: Extract<RootContent, { type: "mdxJsxFlowElement" }>): RootContent[] {
  switch (node.name) {
    case "details":
      return node.children;
    case "FirstRobot":
      return [{ type: "code", lang: "rust", value: example.trimEnd() }];
    case "IntroCards":
      return [{
        type: "list",
        ordered: false,
        spread: false,
        children: introCards.map(({ title, href, description }) => ({
          type: "listItem",
          children: [{
            type: "paragraph",
            children: [
              { type: "link", url: href, children: [{ type: "text", value: title }] },
              { type: "text", value: ` — ${description}` },
            ],
          }],
        })),
      }];
    case "Figure": {
      const props: Record<string, string> = {};
      for (const attr of node.attributes) {
        if (attr.type !== "mdxJsxAttribute" || typeof attr.value !== "string") {
          throw new Error("Markdown figures require static attributes");
        }
        props[attr.name] = attr.value;
      }
      return [{
        type: "paragraph",
        children: [{ type: "image", url: props.src, alt: props.alt, title: props.caption }],
      }];
    }
    default:
      throw new Error(`Missing Markdown conversion for <${node.name}>`);
  }
}

export function guideMarkdown(entry: CollectionEntry<"docs">): string {
  if (!entry.body) throw new Error(`Missing source for ${entry.id}`);
  const parser = entry.filePath?.endsWith(".md") ? markdown : mdx;
  const tree = parser.parse(entry.body);
  visit(tree, (node, index, parent) => {
    if (!parent || index === undefined) return;
    switch (node.type) {
      case "mdxjsEsm":
        parent.children.splice(index, 1);
        return [SKIP, index];
      case "mdxJsxFlowElement":
        parent.children.splice(index, 1, ...blocks(node));
        return [SKIP, index];
      case "mdxJsxTextElement":
        if (node.name === "summary") {
          parent.children[index] = { type: "strong", children: node.children };
        } else if (node.name === "code" && node.children.length === 1 && node.children[0].type === "text") {
          parent.children[index] = { type: "inlineCode", value: node.children[0].value };
        } else {
          throw new Error(`Missing Markdown conversion for <${node.name}>`);
        }
        return [SKIP, index];
      case "image":
      case "link":
      case "definition":
        node.url = absoluteLink(node.url, entry.id);
    }
  });
  // remark escapes the opening bracket of GitHub alert markers.
  const body = writer.stringify(tree).replace(/^> \\\[(![A-Z]+\])$/gm, "> [$1");
  return `# ${entry.data.title}\n\n${entry.data.description}\n\n${body}`;
}
