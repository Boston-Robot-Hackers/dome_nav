# I24 Goals keep returning to the same hard frontier

**Priority**: Medium

**Date Created:** 2026-12-02

## Symptom

Across exploration runs the explorer sends goals to the same
hard-to-reach frontier again after earlier goals there failed.

## What was checked

Recorded as an observation only; no run or goal numbers were written down
with it. The blacklist is cleared once when every target is filtered
(*"clearing blacklist once and retrying"*), which re-admits failed goals.

## Latest theory

Unverified. Either the blacklist radius (0.5 m) is smaller than the
frontier, so a neighbouring cell is picked, or the one-time clearing brings
the frontier back. The planned parking stage of the scorer design
(`design-pass1-scorer.md`, D1) addresses this.
