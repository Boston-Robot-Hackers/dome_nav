# Decisions

**Every question asked of the user that applies to dome_nav, in one list.** Each has an id, `D` and a number. To answer, name it: "D1: yes".

- **Open** questions come first, oldest first. *Blocks* says what cannot go ahead until the answer comes, or "Nothing".
- **Answered** ones follow, in number order, each with the answer and its date.
- A question moves from the first table to the second when it is answered. Nothing is deleted.
- **Ids are this repo's own, from D1** (user, 2026-12-30). An id is never reused. **The next id is D2.** A decision in another repo's list is written with the repo: "dome2 D5".

**A trial (2026-12-30).** Every DOME repo with a `process/` folder has this file. Whether it becomes the rule in `.claude/process.md` is dome_semantic D74.

***Asked as* is the id a question had before 2026-12-30,** in the one sequence dome_semantic kept for all of DOME. Feature and task files written before then use those ids. The definitions, measurements and options behind them are in `~/ros2_ws/src/dome_semantic/process/07-runs/decisions-2026-12-29.md` (local to the Pi, gitignored).

Not yet gathered here: questions that sit as prose in this repo's `current.md` or feature files without an id.

## Open (0)

None.

## Answered (1 rows)

| Id | Asked as | Question | Repo | Recommended | Answer |
|---|---|---|---|---|---|
| D1 | D58 | File a dome_nav issue: a 7 cm object was not avoided with low-obstacle marking on (asked in chat) | dome_nav | Yes | **Yes, with how to reproduce it** (29 Dec); done, I49, pushed |
