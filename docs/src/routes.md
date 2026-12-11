# Competition routes

VEX competition control has three modes: disabled, autonomous and driver. Ozton's runtime uses vexide's scheduler and a route selector on the Brain.

## Application-owned robots

Implement `OztonCompete` for your robot and list its autonomous routines in `ROUTES`. Each `route!` entry pairs a menu label with an async method, function, or closure that takes `&mut Robot` and returns `Result<(), Robot::Error>`, where `Error` is the robot's `OztonCompete` associated type. Ozton runs the selected routine on the same robot used by driver control.

```rust,ignore
use ozton::{route, runtime::competition::RobotRoute};

// Inside impl OztonCompete for Robot
const ROUTES: &'static [RobotRoute<Self>] = &[
    route!("Forward", Self::forward),
    route!("Skills", Self::skills),
    route!("Disable", async |_| Ok(())),
];
```

For a robot with distinct match and skills layouts, implement
`runtime::competition::FieldRoutes` and use field-bound entries:

```rust,ignore
use ozton::runtime::competition::{FieldRoutes, RouteField};

// Inside impl OztonCompete for Robot:
const ROUTES: &'static [RobotRoute<Self>] = &[
    route!("Disable", async |_| Ok(())),
    route!("Match", field = RouteField::Match, Self::match_auton),
    route!("Skills", field = RouteField::Skills, Self::skills),
];
```

The field-bound macro calls `prepare_route_field` on the robot before the
handler. If preparation fails, the route is not run and ordinary fault
cleanup applies. The application chooses its game-specific geometry and
physical perimeter independently. If switching optical geometry, use
`Localization::set_surface_map` while stopped; it recompiles sensor masks
and invalidates the old pose. Register the route's known starting pose
before motion. Untagged routes such as Disable remain available.

Use distinct menu labels. The Brain menu displays the registered routes in order and starts on the first one. Add a no-op route explicitly to offer a Disable option. A driver-only robot can omit `ROUTES` to skip the selector. The selected route future is boxed once per autonomous activation so routines with different future types fit in the same static list.

Ozton cancels the route when field control leaves autonomous and stops robot
outputs on entering Disabled. A route that returns early also receives output
cleanup.

Build and attach the UI in the async startup block passed to `ozton::run` or
`ozton::run_with_metadata`. The stock UI can show a message while devices initialize.

```rust,ignore
use ozton::prelude::*;

let mut ui = Ui::builder(display).build();
ui.show_initializing("Initializing robot - keep stationary");
let robot = initialize_hardware().await?;
Ok(Runtime::new(robot).with_ui(ui))
```

The builder uses the stock dark theme. Use `with_theme` to change its colors or `with_background` to draw behind the menu. For a custom UI, pass a selector factory to `with_ui`. The factory receives the registered choices in order and returns a `RouteSelector`. Initialize it on the first choice.

Select a route while disabled. Ozton reads the selection when autonomous begins. See [the complete first robot](getting-started.md) for context.

## Mode changes

When the mode changes, the previous callback stops being polled; Ozton-owned TaskSlot work is scoped to that activation. Code must yield to the executor. Independent detached tasks are your responsibility. A direct autonomous-to-driver transition need not clear latched motor commands; driver code should explicitly command every output it owns. A disabled activation stops outputs. Normal route completion, faults and motion cleanup may also stop motors.

Use mode_changed to reset application state without accidentally issuing an old mode's motor outputs. Do not hold RefCell borrows across await points.


## Unreachable goals

Routes are authored in advance. Motion commands report insufficient clearance,
tracking faults, cancellation or failure to settle rather than searching for
an alternative route. Propagate faults unless the application can explicitly
establish a safe next action. Do not silently retry or skip failed scoring moves.
