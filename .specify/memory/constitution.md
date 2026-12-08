# Defender Constitution

## Core Principles

### I. Layers Own Their Concerns, Dependencies Point Inward (NON-NEGOTIABLE)

Imports follow one direction: `handler` → `usecase` → `services` / `gateways` → `entities`.
A module MUST NOT import from a layer further out than its own.

- **Handlers** (`src/defender/handler`) are the entry adapters: the ROS 2 node, the rosbag
  replay and the CLI commands. They turn transport messages into tracker updates, call a use
  case and hand its result to gateways. They MUST NOT decide modes, targets or wheel commands.
- **Use cases** (`src/defender/usecase`) own the flow of one control tick or one chassis test.
  They MUST NOT import `rclpy`, ROS message types or anything from `handler`.
- **Services** (`src/defender/services`) are pure logic: tracking, geometry, mode selection,
  behaviours, motion control, wheel mixing. They MUST NOT import `rclpy` or touch I/O.
- **Gateways** (`src/defender/gateways`) wrap the outside world we write to — motor commands
  (ROS topics, UDP) and telemetry. They play the role `repos` play in a database service.
- **Entities** (`src/defender/entities`) are frozen `@dataclass(kw_only=True)` objects — the
  shared vocabulary. They MUST NOT import another part of the project or a framework (no rclpy,
  Pydantic, PyYAML).

Across a layer boundary exactly two things may be imported: the abstract base class and the
`get_*` factory returning an instance of it. Importing a concrete `*Impl` across a boundary is
forbidden.

Rationale: the decision core must run unchanged on the robot, in a rosbag replay and in a
synthetic test. The day a service imports `rclpy` to name a message type, offline replay and
host-side tests stop being possible, and nobody notices until the field.

### II. Configuration Stops at the Composition Root

`DefenderConfig` is loaded once from YAML by `get_config()` after `main.py` sets its path. It
MUST be read only inside a composition root — `main.py` or a `get_*` factory. Configuration
travels downward as individual named values; passing `DefenderConfig` or one of its sections
into a constructor is forbidden, however many parameters the honest alternative needs.

Every parameter is documented in `specs/001-defender-goalkeeper/contracts/config.md`. Invalid
configuration MUST be rejected by a validator at load time (unknown keys included), never
discovered at the first tick.

Rationale: a component holding the whole config can read anything, so its real dependencies
stop being visible in its signature and stop being substitutable in a test.

### III. Every Seam Is an Abstract Base Class, Reached Through a Cached Factory

A replaceable boundary MUST be an `ABC` whose abstract methods `raise NotImplementedError()`;
a bare `pass` body is forbidden. Implementations MUST match the abstract signature exactly.

Dependencies are wired only through module-level `get_*()` factories declared with the
`@factory` decorator from `core/config.py` — `lru_cache(maxsize=1)` plus a registry, so that
`set_config_path()` drops every cached instance at once. Factories take no arguments, except
a handle that only the lifecycle owner has (the ROS node). Callers MUST NOT construct
implementations themselves; tests construct implementations directly or go through factories
after `set_config_path()`. Ad-hoc DI containers are not introduced.

Rationale: the ABC is the only thing an outer layer may see, so it carries the whole contract;
the factory is the single place an implementation is chosen.

### IV. Pass an Object, Not a Bag of Fields

Use-case methods take a single entity, never a row of positional fields: one control step is
`DefendUseCase.tick(snapshot: WorldSnapshot) -> Decision`. Time enters the core only through
the objects passed in (`snapshot.now`), never from a clock read inside services, so the same
input always produces the same decisions.

Rationale: a bag of fields grows by one argument per feature at every call site; a hidden clock
makes replay non-deterministic.

### V. The Robot Fails Safe (NON-NEGOTIABLE)

The wheels receive a zero command at start-up until a fresh robot pose exists, whenever the
robot pose is older than its timeout, when a control tick raises, and before the process exits
(SIGINT, SIGTERM, error). A command is published on every tick, zero included, so the ESP32
watchdog can tell a live controller from a dead one. Every target passes through the allowed-
area clamp: the robot is never sent past the posts, behind the goal line or into a wall.

Rationale: a goalkeeper that drives off on stale data is worse than one that stands still, and
the laptop and the Wi-Fi link both fail during matches.

### VI. Resources Are Owned by the Lifecycle

The ROS context, node, publishers and sockets are opened by the handler that runs them and
closed in its `finally` block, in reverse order, after the stop command has been sent. Nothing
connects at import time; consumers receive an open handle and MUST NOT open their own.

Rationale: a resource opened by its consumer has no owner to close it, and a context shut down
before the stop is published leaves the motors running.

### VII. Comments Are Rare, Docstrings Explain Why

Code MUST NOT be annotated with inline `#` comments that narrate or label blocks of code. If a
block needs a name, it becomes a function; if it needs a reason, the reason goes in the
docstring of the function or class that contains it.

Docstrings belong to modules, classes and functions, and only where they carry something the
name and signature cannot: a contract, a non-obvious constraint, the reason for a choice, the
failure a design prevents. Abstract methods are the case where a docstring is expected.

`#` is acceptable only where a docstring is impossible — YAML configuration, shell snippets —
and for tool pragmas (`# type: ignore[...]`, `# noqa: ...`). There it stays minimal.

Rationale: an inline comment drifts from the code it describes; a docstring travels with it.

### VIII. Fix the Cause, Verify by Running

When a defect can be corrected at its source or masked downstream, the source fix is required.
A change is verified by executing the affected path — unit tests, scenario tests on the
simulator, and for anything that touches ROS a real run in the `ros2-jazzy` distrobox (live
topics or a rosbag). Reports MUST distinguish what was observed from what was inferred. No
unused code, field or parameter is kept "for later".

## Technology Constraints

- **Stack**: Python 3.12 (the ABI of rclpy in ROS 2 Jazzy), rclpy, rosbag2_py, pydantic v2,
  PyYAML. Runs inside the `ros2-jazzy` distrobox; the venv is built from `/usr/bin/python3`
  with `--system-site-packages`.
- **Dependencies** MUST be added with `uv add` (latest version); hand-editing
  `[project.dependencies]` is forbidden.
- **Typing**: `X | None` and built-in generics; `StrEnum` wherever a field has a fixed set of
  values; no `dict[str, Any]` when the shape is known.
- **Units**: metres, seconds, radians (counter-clockwise from +X), m/s. Body frame: x forward
  (towards the green disc), y left.
- **Logging**: stdout, one JSON object per line.

## Development Workflow

- A non-trivial change goes through Spec Kit (`/speckit-specify` → `/speckit-plan` →
  `/speckit-tasks` → `/speckit-implement`); the plan's Constitution Check MUST name any
  principle it cannot satisfy before implementation starts.
- A change is done when `uv run ruff check .`, `uv run ruff format --check .`,
  `uv run ty check src tests` and `uv run pytest -q` pass.
- Tests of the core need neither ROS nor the robot: services are exercised directly, the use
  case through the mini-simulator in `tests/sim.py`.
- Commit messages follow Conventional Commits — lowercase, imperative, concise.
- Concerns found but not acted upon are stated explicitly, never silently fixed or dropped.

## Governance

This constitution supersedes `CLAUDE.md` and habit on matters of principle. `CLAUDE.md` remains
the runtime guidance — the map of the repository, its commands and its traps. Where a document
and the code disagree on a fact, the code wins and the document is corrected.

A specification or plan that cannot satisfy a principle MUST record the deviation and its
justification in that feature's `plan.md`.

Amendments are made by editing this file, bumping the version and the amendment date in the
same change. Versioning is semantic: MAJOR — a principle removed or redefined; MINOR — a
principle or section added or materially expanded; PATCH — wording only.

**Version**: 1.0.0 | **Ratified**: 2026-12-08 | **Last Amended**: 2026-12-08
