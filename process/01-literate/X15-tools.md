---
version: "1.1"
generated: "2026-12-15"
covers:
  - tools/build_rooms.py
  - tools/explore_replay.py
---

# Command-line Tools: `tools/build_rooms.py` and `tools/explore_replay.py`

## What these are

Two thin command-line wrappers over library code that is documented elsewhere. Each one parses arguments, calls the library, and prints a summary. Both put the repo root on `sys.path`, so they run from a checkout with `python3 tools/<name>.py` and need no installed package.

## `build_rooms.py`: rooms and doors of a saved map

```bash
python3 tools/build_rooms.py kitchen [--maps-dir DIR] [--out-dir DIR]
```

It loads a saved map (from `DOME_HOME`'s `slam_maps` by default), finds its doors and rooms (chapter 18), and writes two products beside the map, or into `--out-dir`:

- **`<map>.rooms.yaml`**: the document from `room_builder.product_document`, stamped with today's date.
- **`<map>.rooms.png`**: the picture from `room_picture.draw_rooms`.

```mermaid
flowchart LR
    M[saved map<br/>.pgm/.yaml] -->|load_saved_map| B[build_rooms]
    B -->|product_document| Y[.rooms.yaml]
    Y -->|draw_rooms| P[.rooms.png]
```

**The map's own files are only read**, never written. The tool's value is in its messages, which turn silent outcomes into sentences:

- **A missing map** exits with "cannot be built" and the reason.
- **No door found** says the floor is one room, or that its walls are not clean.
- **A room whose centroid lies outside it**, such as an L-shaped room, gets a warning. Anything that labels a room at its centroid would draw the label in the wrong place.

## `explore_replay.py`: re-scoring recorded decisions

```bash
python3 tools/explore_replay.py ~/.dome/telemetry/explore-<date>-<map>.decisions.jsonl
```

During a run, the explorer records each goal choice with its candidates (`decision_record`, appendix X13). This tool reads such a file and **replays every decision through alternative scorers** (`decision_replay`, chapter 13), then prints the comparison.

This is *offline evaluation*: a scorer change can be judged on real runs without driving the robot again. The whole tool is one line of composition:

```python
print(format_replay(replay_all(read_decisions(args.decisions))))
```

## Observations

- **`sys.path.insert`** works but runs the checkout's code even when an installed version differs. Registering both tools as `console_scripts` in `setup.py` would run the installed code, as the nodes do.
- **`build_rooms.py` overwrites without asking.** That is fine for generated products, but `--out-dir` pointing at the maps folder (the default) means an earlier `.rooms.yaml` that was edited by hand would be lost.
- **`explore_replay.py`'s `description=__doc__` is `None`**, because the module has no docstring, only comments. `--help` therefore shows no description. Moving the header comment into a docstring would fix it.
