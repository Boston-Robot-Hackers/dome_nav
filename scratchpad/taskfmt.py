import re, sys, pathlib
ROOT = pathlib.Path("/home/pitosalas/ros2_ws/src/dome_nav/process/04-tasks")
APPLY = "--apply" in sys.argv
STEP = re.compile(r"^## (TF\d+\.\d+|T\d+)\s+[—–-]+\s+(.*)$")
STATUS = re.compile(r"^\*\*Status\*\*\s*:\s*(.*)$")
RESULT = re.compile(r"^\*\*[^*]*[Rr]esult")
OTHER = re.compile(r"^\*\*(Description|Test|Expected|Status)")
for folder in ("notdone", "done", "deferred"):
    for path in sorted((ROOT / folder).glob("TF*.md")):
        lines = path.read_text().split("\n")
        if any(l.strip() == "## Status" for l in lines): print("skip (has table)", path.name); continue
        heads = [i for i, l in enumerate(lines) if l.startswith("## ")]
        steps = [i for i in heads if STEP.match(lines[i])]
        if not steps: print("NO STEPS PARSED", folder, path.name); continue
        rows, drop, moved, ok = [], set(), [], True
        for i in steps:
            end = min([h for h in heads if h > i] + [len(lines)])
            sid, title = STEP.match(lines[i]).groups()
            st = [k for k in range(i + 1, end) if STATUS.match(lines[k])]
            if len(st) != 1: print("STATUS PROBLEM", folder, path.name, sid, len(st)); ok = False; break
            k = st[0]; text = STATUS.match(lines[k]).group(1); drop.add(k); k2 = k + 1
            while k2 < end and lines[k2].strip() and not lines[k2].startswith(("**", "-", "#", "|", "`")): text += " " + lines[k2].strip(); drop.add(k2); k2 += 1
            if k2 < end and not lines[k2].strip(): drop.add(k2)
            rows.append((sid, title.strip(), text.strip().replace("|", "\\|")))
            if folder == "notdone":
                r = [k for k in range(i + 1, end) if RESULT.match(lines[k])]
                if r:
                    block = range(r[0], end)
                    if any(OTHER.match(lines[k]) for k in block): print("  results not at end of step, left in place:", path.name, sid)
                    else: moved.append((i, r[0], end))
        if not ok: continue
        tf = re.match(r"(TF\d+)", path.name).group(1)
        res_text = []
        for i, a, b in moved:
            body = lines[a:b]
            while body and not body[-1].strip(): body.pop()
            res_text += [lines[i], ""] + body + [""]
            for k in range(a, b): drop.add(k)
        out = []
        for n, l in enumerate(lines):
            if n == steps[0]:
                out += ["## Status", "", "| Step | Title | Status |", "|---|---|---|"] + [f"| {a} | {b} | {c} |" for a, b, c in rows] + [""]
                if moved: out += [f"Results of runs and measurements: `process/04-tasks/results/{tf}-results.md`.", ""]
            if n in drop: continue
            out.append(l)
            if any(n == a - 1 for _, a, _ in moved) and False: pass
        # leave a blank line before the next heading where a results block was cut
        text = re.sub(r"\n{3,}", "\n\n", "\n".join(out))
        text = re.sub(r"([^\n])\n(## )", r"\1\n\n\2", text)
        notdone = sum(1 for r in rows if not r[2].lower().startswith("done"))
        print(f"{folder}/{path.name}: {len(rows)} steps, {notdone} not done, results moved from {len(moved)} steps, {len(path.read_text())} -> {len(text)} B")
        if APPLY:
            path.write_text(text)
            if moved:
                (ROOT / "results").mkdir(exist_ok=True)
                (ROOT / "results" / f"{tf}-results.md").write_text(f"# {tf} results\n\nRun results and measurements for `{path.name}`, by step.\n\n" + "\n".join(res_text).rstrip() + "\n")
