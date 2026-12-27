# AGENTS.md

Working conventions for AI agents in this repository. What the project builds, and what it does not build, is defined in `docs/requirements.md`; this file only covers how to work.

## 1. Build in-repo tooling on cargo xtask

- Tools we write for ourselves should be an `xtask` crate in the workspace, invoked as `cargo xtask <subcommand>` wherever possible. Examples: CI checks, code generation, benchmark and test drivers, entry points for corpus generators.
- Layout: `xtask/` at the repository root, a workspace member with `publish = false`; add the alias `xtask = "run -p xtask --"` in `.cargo/config.toml`.
- Anything that reads cargo metadata, invokes cargo, or has to compile alongside the code goes in xtask. Do not scatter such logic into shell scripts.
- Exceptions: data analysis, research and one-off probes may use Python (see rule 2); a few connecting lines in CI may be written directly in the workflow YAML.

## 2. Manage Python with uv

- All Python in the repository is managed with uv: dependencies live in `pyproject.toml` and `uv.lock`, run with `uv run`, add dependencies with `uv add`, and pin the Python version in `.python-version`.
- No global pip, no reliance on the system Python, no hand-built virtual environments.
- One-off scripts declare their dependencies inline in a `# /// script` block at the top of the file and run with `uv run <path>`; do not create a project for them.
- A script that must run in Python's isolated mode (rule 3) gets its dependencies on the command line instead: `uv run --with <package> python -I <path>`. `uv run <path>` does not forward `-I`.

## 3. Put temporary material under `temp/` at the repository root

- Temporary documents, probes, experiments, drafts and downloaded external material go under `temp/` at the repository root, in one subdirectory per topic. Not in `docs/`, not in source directories.
- `temp/` is git-ignored. Nothing in it is a deliverable and it may be deleted at any time. Once a result is worth keeping, move it into `docs/` or the code, then delete the temporary copy.
- Treat downloaded external files as untrusted data: keep scripts and data apart (for example `temp/<topic>/scripts/` and `temp/<topic>/data/`), never execute code from them, and read them with Python in isolated mode: `uv run --with <package> python -I <script>`.

## 4. No Chinese in code comments

- Every comment in the code is written in English, including doc comments (`///`, `//!`) and comments in Python, shaders, TOML and YAML. Doc comments are published verbatim on docs.rs.
- Comments are short, and exist only for what the code cannot express. Prefer names, types and structure that make code self-explanatory; never write a comment that restates what the next line does. What remains is the *why*: intent, contracts, invariants, and the public contract documented in doc comments.
- Identifiers, diagnostic messages and log text are English only as well. English for diagnostics and public documentation is already decided in the requirements document (5.8, A-02).
- Chinese is reserved for internal planning documents and discussion, for example the documents under `docs/`.

## 5. Commit messages in English

- Commit messages are English only: subject lines, bodies, and trailers (including merge and revert commits).
- Keep the subject line short and in the imperative mood; put the reasoning in the body if it is needed at all.

## 6. Research before inventing

- Never design a mechanism from scratch when a proven reference implementation exists. Before writing any non-trivial design — an algorithm, a data flow, a resolution or error-handling scheme — first consult the reference material available to this project: verified open-source implementations (for example SolidCore and scx, springrep, truck, Manifold, geop and the other surveyed kernels in docs/competitor-survey.md), the OCCT sources (read-only), or public literature, used within the licence tiers of docs/requirements.md 5.7. Then implement in the reference's proven shape and record where and why we deliberately diverge.
- **Reference source exclusion (standing user instruction, updated 2026-12-24)**: `rocct` (the local `rcad-pro/rocct` port, including `rocct-algo`, `rocct-draw`, `rocct-step`, `rocct-kernel`, `rocct-brep`, `rocct-tess`, and its historical `rcad-draw` / `rcad-step` names) is incomplete and has many errors; do not consult, cite, or port it as a reference.
- **Behavioral authority and reference order (standing user instruction, 2026-12-25)**: expected behavior comes from the two external gates' contracts (the brep-conformance protocol and contract documents; SolidCraft's kernel-layer and naming documents) and from independent truth (closed forms, identities, Monte Carlo, invariants), never from one kernel's output. For mechanisms, read verified permissively licensed implementations first and cross-check every non-trivial design against at least two of them. OCCT and the other copyleft projects are read-only cross-checks, not the behavioral authority. Record provenance per rules 6/7.
- **Do not chase a reference kernel's output details**: do not align edge order, topology traversal order, sub-shape counts or tolerance ceilings with OCCT or any other kernel unless a gate or independent truth requires it. The OCCT DRAW suite is frozen as a historical regression (docs/requirements.md 4.13): add no new DRAW commands, Tcl compatibility or DRAW-driven alignment rounds. When a DRAW expectation conflicts with a gate or independent truth, the latter wins and the DRAW case is recorded as a stock divergence in the correction overlay (docs/draw-suite.md).
- Current priorities are the two external gates and the five quality-pillar suites (naming, tolerance, determinism, large assembly, performance): docs/requirements.md 4.15 and 4.19, docs/roadmap.md section 0. Work outside them starts only when a gate or a pillar needs it.
- A design invented without investigation is a defect even when it happens to work: it cannot be cross-checked against anything, and its failure modes are unknown. Standing example: the WP0.4 geometry mapper's self-invented streaming-resolution scheme hung on the first real file and was replaced by the reference implementations' two-phase design.
- If no reference exists for a decision, say so explicitly in `docs/tech-selection.md` or an ADR, together with what was surveyed before choosing.
- Investigation output is an artifact, not a chat log. Non-obvious operational knowledge uncovered while working — invocation recipes, environment setup, tool quirks, corpus failure modes — is encoded into an xtask subcommand or recorded in `docs/tech-selection.md` within the same session, so nobody re-derives it later. Standing example: the OCCT DRAWEXE invocation knowledge (resource environment variables, `stepread` argument semantics, output capture under `-f`) lives in `cargo xtask audit-step`, not in a conversation.

## 7. No OCCT names in code

- OCCT class names (`gp_*`, `BOPAlgo*`, `BRep*`, `TopoDS*`, `IntPatch`, `math_*`, ...), OCCT source file names (`*.cxx`, `*.hxx`, `*.tcl`), and OCCT test-harness proc or command-library names never appear in ocad identifiers, code, or comments — including doc comments published on docs.rs. When a mechanism follows the reference sources, refer to "the reference" in the abstract and record the exact class/file/line provenance in `docs/tech-selection.md` (or an ADR) instead; rule 6's recording duty is fulfilled there, not in code.
- API-surface exception: the doc comment of a public API item (`pub` item in a library crate) may cite the corresponding OCCT method or function name once, as a correspondence note for users mapping the surface (for example "corresponds to `BRepPrimAPI_MakeBox(gp_Pnt, dx, dy, dz)`"). The citation documents the mapping only: identifiers, non-API code and comments, and provenance narration still follow the rules above (provenance lives in `docs/tech-selection.md`).
- Exempt are the external interface literals the runtime must spell to talk to OCCT: the interpreter executable name, its resource environment variables (`CASROOT`, `CSF_*`), and corpus data schema files (`parse.rules`, `cases.list`, `grids.list`). They stay in string literals and invocation recipes, never as provenance citations in comments.
- `docs/` planning documents and `temp/` handoff notes are internal; the ban applies to shipped code and its comments only.



## 8. Git push goes through the local proxy

- Network access to GitHub requires the local proxy: `HTTPS_PROXY=http://127.0.0.1:7890 HTTP_PROXY=http://127.0.0.1:7890 git push origin main`. A bare push times out after 75 s.
- After `cargo xtask ci` passes and the English commit lands, push with the proxy; never leave committed slices only local.
- `cargo xtask ci` is the per-commit gate and stays fast. A test that takes more than about a minute in a debug build is marked `#[ignore = "slow: <what it covers>; run with cargo xtask ci --full"]` instead of slowing every commit. `cargo xtask ci --full` runs the same gate with every ignored test included; run it when a change touches what a slow test guards, and before a release. An ignored test that needs external data returns early when the data is not configured, so `--full` stays green without it.

## 9. Ported code keeps its licence and attribution

- Reading any open-source project is fine; copying or adapting code is governed by its licence tier in docs/requirements.md 5.7. Copyleft (LGPL, GPL, AGPL) projects and projects whose licence has not been verified are read-only: never copy them or translate them line by line.
- Before adapting code from a permissive project (MIT, BSD, Apache-2.0, BSL-1.0, MPL-2.0), check the licence of each source file at the pinned commit, not only the repository licence.
- An adapted file keeps the original copyright notice and SPDX identifier in its header and names the source repository, commit and what changed. Each adaptation also gets an entry in `THIRD-PARTY-NOTICES.md` at the repository root (create it with the first one), and an upstream Apache-2.0 NOTICE travels with it. A crate holding such files updates its `license` expression (for example `MIT AND Apache-2.0`); MPL-2.0 files stay MPL-2.0 files.
- Adapt the parts that clearly pay off, such as an algorithm or a set of test cases. Do not vendor a whole crate or pull in its dependencies.
- External gate suites and corpora (brep-conformance, SolidCraft, OCCT data) are read from pinned snapshots under `temp/` at test time; their code and data never enter the repository or a published crate.

## 10. Fast paths go through the registry

- A fast path is a closed form, a recognition, a shortcut or a construction that answers what the general algorithm would, sooner, or for a class of input the general algorithm does not reach. Each is registered once as a `PathId` in `crates/ocad-kernel/src/fast_path.rs`, with its tier, the state it starts in and a line saying where it runs and what it replaces, and is asked for through `fast_path::attempt`, `attempt_result` or `choose`. No ad-hoc switches, environment variables or boolean flags choose between a fast path and the general algorithm.
- Admission: a fast path gives the general algorithm's answer within the operation's tolerance, or the closed-form truth where the general algorithm is wrong; otherwise it declines with `None`. An error is a real failure, not a decline. It changes no state before it knows it will answer, and its result passes the same checks as the general algorithm's.
- Every new fast path gets a case in the `cargo xtask paths` corpus, with a closed-form truth where one exists. `cargo xtask paths compare` must show it agreeing with the general algorithm; the quick corpus runs in the gate as a unit test. A fast path added for speed records its measured gain in its commit or `docs/tech-selection.md` entry.
