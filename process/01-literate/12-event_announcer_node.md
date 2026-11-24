---
version: "1.0"
generated: "2026-11-24"
---

# Making the Robot Say What It's Doing — `event_announcer_node.py`

When you follow the robot down a hallway you can't read a terminal. The
**event announcer** listens to `/dome_nav/events` and turns each important
event into a short spoken sentence on `/announcement`. dome_voice's
`speech_output` speaks it.

It's deliberately a **separate, optional node**:

- The explorer and slam_manager don't know speech exists. They only emit
  events (`X09-explore_events.md`).
- Without the `announcer` launch unit, nothing is spoken and nothing else
  changes.
- It runs **on the robot**, next to the speaker. The event rows come over the
  network from wherever the explorer runs.

```mermaid
sequenceDiagram
    participant X as explorer (VM or robot)
    participant A as event_announcer (robot)
    participant S as speech_output (dome_voice)
    X->>A: /dome_nav/events {"event":"goal_result","goal_num":3,"status":"reached",...}
    A->>A: phrase_for(row) → "Goal 3 reached."
    A->>S: /announcement (PRIORITY_STATUS, source="dome_nav")
    S->>S: piper → aplay
```

## Why the message lives in `dome_voice_msgs`

`/announcement` used to be typed `dome_control/msg/Announcement`. Using it
would have made dome_nav depend on dome_control, which breaks the spec's "no
direct dome_control interface". It would also have pulled in `dome_semantic`,
through dome_control's own dependencies.

F38 moved the message, unchanged, into a new message-only package,
**`dome_voice_msgs`**. dome_control, dome_voice and dome_nav all depend on it.
The topic type is now `dome_voice_msgs/msg/Announcement`.

## The phrase table

`phrase_for(row)` is a **pure function** from an event row to a sentence, or
`None`. Keeping it free of ROS means every phrase is unit-tested without a
node.

The phrases come in three kinds:

1. **Fixed**, in a dict lookup: `wedged`, `no_frontier`, `blacklist_cleared`,
   `map_fresh`, `map_saved`, `map_save_failed`, `map_load_failed`.
2. **Templated per outcome**, `session_end`:

   ```python
   SESSION_END_PHRASES = {
       "EXPLORED_DONE": "Exploration done, {reached} of {goals_sent} goals.",
       "NO_TARGETS_BLOCKED": "Exploration blocked, {reached} of {goals_sent} goals.",
       "STOPPED": "Exploration stopped.",
   }
   ```

   `.format(**row)` fills the counts straight from the row. An unknown outcome
   raises `KeyError`, which is the point: a new outcome should get a phrase,
   not silence.
3. **Small helpers** for goals, where the sentence depends on fields:

   ```python
   def goal_result_phrase(row):
       goal_num, status = row["goal_num"], row["status"]
       if status == "reached":
           return f"Goal {goal_num} reached."
       if status == "stuck":
           return f"Goal {goal_num}, I'm stuck."
       return f"Goal {goal_num} failed, {status}."
   ```

### Writing for the ear

The phrases are short, and the key fact comes early, so a listener catches it
while moving. Two details matter for text-to-speech:

- **Distances round to one decimal.** `"2.1 meters"` is read "two point one".
  `2.134` would be read digit by digit.
- **A negative `dist_m` means the pose was unknown.** The phrase drops the
  distance instead of saying "minus one meters".

## Why no rate limiter

The plan called for at most one phrase every ~3 s, with the latest event
winning. It was dropped:

- `speech_output` already **serializes**: it speaks inside its subscription
  callback, one message at a time, in arrival order, with a 10-deep queue.
- dome_nav emits only about **two events per goal**, spread over tens of
  seconds.
- "Latest wins" would mostly drop **"Goal N reached"**, which usually arrives
  within a second of the next "Goal N+1…". That's exactly the line the user
  asked to hear.

## Observations and possible improvements

- **There's no back-pressure if events ever burst.** A flurry of more than
  ten events would overflow `speech_output`'s queue, and the speaker would
  fall behind the robot. Using `dedup_key` per event type, or coalescing only
  bursts, would be the next step if it happens in practice.
- **Everything is `PRIORITY_STATUS`.** `wedged` and `map_save_failed` arguably
  deserve a higher priority if `speech_output` ever honors priority. Today it
  doesn't.
- **The wording is in code.** Fine for one robot. A YAML phrase table would let
  someone retune the voice without a rebuild.
- **Phrase/event drift.** A new event name in the explorer is silently
  unspoken. A test that every event emitted with a summary has a phrase would
  close the gap.
