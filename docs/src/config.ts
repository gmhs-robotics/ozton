export const SITE = {
  name: "Ozton",
  tagline: "Rust firmware, simulation and replay for VEX V5.",
  url: "https://ozton.eli.best",
  repo: "https://github.com/gmhs-robotics/ozton",
  editBase: "https://github.com/gmhs-robotics/ozton/edit/main/docs/src/content/docs",
  license: "MIT / Apache-2.0",
};

export interface NavItem {
  label: string;
  href: string;
  external?: boolean;
}

export const TOP_NAV: NavItem[] = [
  { label: "Learn", href: "/docs/" },
  { label: "Hub", href: "/docs/hub/" },
  { label: "Simulator", href: "/docs/simulator/" },
  { label: "iOS", href: "/docs/ios/" },
  { label: "API", href: "/docs/api/" },
];

export interface SidebarLink {
  label: string;
  slug: string;
  href: string;
}

export interface SidebarGroup {
  title: string;
  items: SidebarLink[];
}

export const SIDEBAR: SidebarGroup[] = [
  {
    title: "Start here",
    items: [
      { label: "Introduction", slug: "index", href: "/docs/" },
      { label: "Your first robot", slug: "getting-started", href: "/docs/getting-started/" },
      { label: "How Ozton fits together", slug: "architecture", href: "/docs/architecture/" },
      { label: "Coordinates and units", slug: "coordinates", href: "/docs/coordinates/" },
    ],
  },
  {
    title: "Robot framework",
    items: [
      { label: "Drivetrains and controls", slug: "drivetrain", href: "/docs/drivetrain/" },
      { label: "Autonomous motion", slug: "motion", href: "/docs/motion/" },
      { label: "Tracking and localization", slug: "localization", href: "/docs/localization/" },
      { label: "Surface maps", slug: "surface-maps", href: "/docs/surface-maps/" },
      { label: "Autonomous routes", slug: "routes", href: "/docs/routes/" },
      { label: "Mechanisms and tasks", slug: "mechanisms", href: "/docs/mechanisms/" },
    ],
  },
  {
    title: "Tools and apps",
    items: [
      { label: "Ozton Hub (desktop)", slug: "hub", href: "/docs/hub/" },
      { label: "Drive the simulator", slug: "simulator", href: "/docs/simulator/" },
      { label: "Onshape and components", slug: "sim-components", href: "/docs/sim-components/" },
      { label: "Ozton for iPhone", slug: "ios", href: "/docs/ios/" },

      { label: "Building and uploading", slug: "deploy", href: "/docs/deploy/" },
    ],
  },
  {
    title: "Testing and replay",
    items: [
      { label: "Behavior tests and MCP", slug: "testing", href: "/docs/testing/" },
      { label: "Recording and replay", slug: "recording", href: "/docs/recording/" },
      { label: "Calibration", slug: "calibration", href: "/docs/calibration/" },
    ],
  },
  {
    title: "Branding",
    items: [
      { label: "Brand guide", slug: "branding", href: "/docs/branding/" },
      { label: "Design specification", slug: "design-system", href: "/docs/design-system/" },
    ],
  },
  {
    title: "Reference",
    items: [
      { label: "API and crate map", slug: "api", href: "/docs/api/" },
      { label: "Development & contributing", slug: "contributing", href: "/docs/contributing/" },
    ],
  },
];

export function flatSidebar(): SidebarLink[] {
  return SIDEBAR.flatMap((g) => g.items);
}

export function markdownPath(slug: string): string {
  return `/docs/${slug}.md`;
}

export const introCards = [
  {
    title: "Your first robot",
    description: "Build a minimal two-motor robot with driver control and one autonomous route.",
    href: "/docs/getting-started/",
  },
  {
    title: "Try the 3D simulator",
    description: "Drive the 28002A starter, change its first manoeuvre and replay the result.",
    href: "/docs/simulator/",
  },
  {
    title: "Open Ozton Hub",
    description: "Launch the desktop workspace for 3D replay, robot setup, diagnostics, and uploads.",
    href: "/docs/hub/",
  },
  {
    title: "Find your project files",
    description: "See which settings belong in CAD, Cargo, Rust and the Hub project.",
    href: "/docs/architecture/",
  },
];
