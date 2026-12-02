# General
* No code without a task; no task without a feature; no feature contradicting the spec.
* After creating a feature + task file, stop and present the plan; no code until approved. A feature parked there blocks nothing else: it waits in `notdone/` until picked up.
* **Agree the output before building it.** For anything a person reads (page, report, email, chart), make a prototype by hand from real data and change it with the user until they say it is settled. Only then write the code and tests; wording and layout change several times once seen.
* Simple bug fixes and refactors (no spec or behaviour change) skip the feature/task pair: log a chore. Any bug fix or regression gets a test.
* Switching between task, feature and chore: stop and ask first.
* **Spend tokens on purpose.** Read the part of a file you need, not the whole file; filter or trim command output before printing it.
* Fix visible, low-risk follow-on inconsistencies (an unfilled placeholder, a stale cross-reference, mismatched numbering) in the same pass, without asking about each.

# current.md
* `process/02-doc/current.md` is read every session, so its size costs every session. Budget: **about 6 KB / 120 lines**.
* It holds only `## Open`. First `### Pick up here (YYYY-MM-DD)`: the latest handoff, replaced each checkpoint; the SessionStart hook prints only this. Then grouped lists of what is open, one or two lines per item (`### Next`, `### Waiting on people`, `### Decisions pending`, `### Blocked`, `### Open issues`, ...).
* Done → `history.md` (newest first). Durable facts (how things work, commands, architecture) → `notes.md`. Hazards needed before *any* edit → CLAUDE.md, which is always loaded. Detail stays in feature, task and issue files; current.md points to them.

# Features, tasks, issues, chores
* **Files:** `FNN-<slug>.md` in `process/03-features/` and `TFNN-<slug>.md` (same `NN`) in `process/04-tasks/`, each under `{notdone,done,deferred}/`. Issues, numbered, in `process/05-issues/{open,closed,deferred}/`; `closed` means resolved or absorbed into a feature. Each folder's `template.md` shows the format. Chores: one file, `process/04-tasks/chores.md`, `- [ ] <what and why>` → `- [x]`.
* **Numbering is per repo, consecutive from `01`, no gaps:** the next `NN` is one past the highest feature number in all three folders. Other repos' numbers don't matter, even for cross-package work. An imported feature is renumbered, with a banner mapping old → new; its body keeps the old numbers. Issues follow the same rule.
* **`Date Created:`** in every feature and task header, ISO `YYYY-MM-DD`: set when the file is first written and never changed, not even on a move between folders. A task file's date is its own, not its feature's.
* **A feature is a mini-spec:** scope and intent, not task detail. `Tasks File Created: yes` only once the task file exists.
* **A task file is the full list, written before any design or code.** Steps are numbered `TFNN.N` from `.0`, not a bare `T0N`. Status lives in one `## Status` table at the top (step, title, status), not in each step. Results of runs and measurements longer than a few lines go in `process/04-tasks/results/TFNN-results.md` under the step's heading.
* **Tests:** every step says what its test will check, or why none is feasible. The tests themselves are written once, in the feature's dedicated test-writing step, after the behaviour has settled; a step may still be checked by running it. A bug fix gets its test with the fix.
* **Closing:** not until the full test suite exists and passes. Then move the task file to `done/`, set the feature's Done / Tests Written / Test Passing to yes, and move it to `done/`.
* **A convention change** (a new header field, a renumbering) applies to `done/` files too, so the history stays on one convention.

# Writing .md files
* Applies to every hand-written doc and every rewrite of one, except `process/01-literate/` (own prompt in `literate.md`). It holds even where a project's `.claude/` copy is older than the `j3` kit.
* Blank line between paragraphs, always. Short paragraphs; bullets for anything enumerable; **bold** for key decisions; *italics* for emphasis or naming a pattern. Several short, headed subsections beat one block.

# Literate docs
* Apply `.claude/literate.md` to a source module and save as `process/01-literate/<module>.md`.
* **On demand only, with `/literate`:** when a feature closes, before handing code to someone, or when asked. Never as part of a commit and never as a task step. `/checkpoint` only lists the stale ones, leaving out modules CLAUDE.md exempts.

# Git
* **No pull requests.** Run the tests, commit, push; only when asked, with a good message. `/checkpoint` does the whole sequence (tests, ruff, `current.md`, stale docs, commit, push); prefer it.
* **Never hand-edit `Version`, `Created` or `Updated`** in a file header: `.githooks/pre-commit` stamps them (see `.claude/style_guide.md`). The hook works only after `git config core.hooksPath .githooks`, once per clone; check it after cloning.
* **Changelog** (projects with a `CHANGELOG.txt`): before every checkpoint or push, propose one line (newest first, `YYYY-MM-DD  one sentence`) or say why none is needed. Nothing goes in without the user's approval. Unattended scheduled jobs are exempt. CLAUDE.md says who the sentence is for.

# Agents
* Default to **haiku** (`explorer`): finding files and symbols, dependency scans, counting, formatting. **sonnet** (`reviewer`) for analysis, code review, writing and synthesis. **opus** (`reviewer` with `model: opus`) for hard but contained reasoning: novel debugging, deep review of one tricky module. **fable** (`architect`, Fable 5.2) for the top tier: architecture, cross-cutting trade-offs, anything broad or hard to reverse.

# Kit
* `/bootstrap` scaffolds a new project from `.claude/bootstrap.md`; don't follow that file ad hoc.
* Never copy `settings.local.json` into another project: it is machine-local.
* If a project's `.claude/` is older than the `j3` kit, say so and offer to sync.
