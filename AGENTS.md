# AGENTS.md - Claude Code Configuration

## Project Overview

**Veylo** — a browser 3D simulation of a privately owned car driving itself on real downtown Salt Lake City streets during its owner's idle window, then returning home on time. Built for the **Utah Hard Tech Week Hackathon** (Nucleus / Startup State bounty, judging Wed, Oct 28, 2026). Vite + TypeScript + Three.js, static, no backend. The simulation (`src/simulation/`, `src/rendering/`) is kept separate from the driver (`src/autonomy/`).

**Key files:**
- `brief/brief.md` — challenge, judging rubric, required features, demo script. Read it before touching any feature.
- `plans/00-general.md` — phases and which one is blocking.

---

## Hackathon Mode

This is a hackathon build. Ship the demo, not the test suite. Read `rules/hackathon.md` first — it overrides any stricter rule elsewhere.

---

## Rule Files

Rules use the format `[CATEGORY-##]`. **Read only the files relevant to your task** — do not load all of them.

| File | Categories | Load when… |
|------|-----------|------------|
| `rules/hackathon.md` | HACK | Always — scope, speed, testing stance, last mile |
| `rules/ai.md` | AI | Any feature that calls a model, or deciding where AI belongs |
| `rules/typescript.md` | CMT, TS, PKG, ERR, file organization, shared types | Any TypeScript work — the whole app |
| `rules/ui.md` | UI, cards, page headers, forms, side panels | The ride panel and telemetry HUD (ignore Angular-specific parts) |
| `rules/angular.md`, `rules/scss.md`, `rules/firebase.md` | ANG, MAT, SCSS, FB | Not used in this build |
| `rules/git.md` | GIT | Commits or PRs |

**Example**: a driver or simulation task → read `rules/hackathon.md` + `rules/typescript.md`. Skip the rest.

---

## Agent Workflow

- `[AGT-01]` Do NOT use the `superpowers:subagent-driven-development` skill — it's too slow for a hackathon clock. Implement plans directly.
- `[AGT-02]` DO use subagents to parallelize independent work (e.g., backend function + frontend screen, or research while building). Use `superpowers:dispatching-parallel-agents` or the Agent tool directly.
- `[AGT-03]` Use `superpowers:brainstorming` for scoping a new feature, and `superpowers:systematic-debugging` for bugs. Skip `superpowers:test-driven-development` (see `[HACK-08]`).

### Planning in Layers

- `[AGT-04]` The general plan lives in `plans/00-general.md`: high-level phases only, designed to run in parallel, with the blocking phase marked and built first.
- `[AGT-05]` Deep-plan one phase at a time in `plans/phase-##-[name].md` before building it. Keep it a checklist, not an essay.
- `[AGT-06]` One phase per session: plan, build, skim, commit, PR — then start a new session for the next phase. Long sessions drift and forget the brief.
- `[AGT-07]` At the start of a phase session, read the brief, the general plan, and that phase's plan — not the whole repo.

---

## Universal Rules

- Always include a newline at the end of files
- Do NOT add comments to TypeScript code (`[CMT-01]`) — code should be self-documenting
- Only commit or push when explicitly asked (`[GIT-04]`)
