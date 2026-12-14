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

- Never design a mechanism from scratch when a proven reference implementation exists. Before writing any non-trivial design — an algorithm, a data flow, a resolution or error-handling scheme — first consult the reference material available to this project: the OCCT sources (read-only, findings recorded per docs/requirements.md 5.7), the rcad-pro reference repos (`rcad-step`, `rcad-draw`; read-only, roadmap §10), the SolidCore STEP trio, or public literature. Then implement in the reference's proven shape and record where and why we deliberately diverge.
- **Per-layer source hierarchy (standing user instruction — apply it first, every time)**: for DRAW command-face work (new commands, output contracts, argument arities) port from `rcad-draw`'s Rust implementation directly — it is self-written and may be copied wholesale; do not re-derive command semantics from the OCCT C++ command libraries. For geometric engine mechanisms (intersection, extrema, booleans algorithms) the OCCT sources are authoritative — `rcad-pro`'s engine ports have known gaps; consult OCCT and record provenance per rule 7. When in doubt about which layer a piece of work belongs to, it is the layer the *file lives in*: `rcad-draw/src/*.rs` → copy from rcad-draw; `TKGeomAlgo/TKBOPShared` C++ → OCCT first.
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
