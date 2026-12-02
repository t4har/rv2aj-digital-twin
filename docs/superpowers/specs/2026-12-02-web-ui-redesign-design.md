# rv2aj_web redesign + program builder: design

Status: approved by the user ("go ahead", 2026-12-02); the open calls below were made by the builder and are marked.

## Intent

The browser page that watches and commands the RV-2AJ twin (sim and the real arm) gets a premium,
Apple-like look (glass panels, pills, light and dark themes, EN/FR/AR with real RTL) and one new
capability: **programs built from an ordered list of steps** (waypoint moves, gripper open/close,
waits) that preview in 3D and **run on the real arm** as well as in simulation.

## Goals

- Every current feature keeps working: jog, move to point, named poses, gripper, MELFA text check /
  preview / sim play, workspace map + cycle time, log, speed, servo, alarm reset, control ownership.
- Safety behaviour unchanged: password, one controller, preview before motion, typed REAL
  confirmation, hold-to-move on REAL (release = servo OFF + cancel), STOP = cancel (+ servo OFF on
  REAL), "STOP is not an E-stop" visible, 30 % speed warning.
- Program builder: add/edit/delete/reorder steps (drag and keyboard), insert anywhere incl. the end,
  check + preview the whole program, run with progress (done / running / pending), select a waypoint
  to highlight it in 3D, save/open files, export MELFA BASIC.
- Light + dark themes (persisted), EN / FR / AR (persisted, instant, RTL for Arabic).

## Non-goals / anti-goals

- No framework or build step (the page stays static files served by `app.py`, works offline).
- No frontend-only fake success: gripper says "command sent/done" as the server reports; the hand
  has no sensor and the page says so.
- No new way to move the real arm without a fresh preview and a held button.
- MELFA text programs stay simulation-only (unchanged).

## Approaches considered

1. **Sequence -> generated MELFA -> existing planner (chosen, builder's call).** The server turns the
   steps into MELFA BASIC (`J`-variables, `MOV`/`MVS`, `HOPEN`/`HCLOSE`, `DLY`), plans it with the
   tested `rv2aj_melfa` planner (joint limits, reach, straight-line IK, timing), checks collisions
   with MoveIt, and executes segment by segment through the same `FollowJointTrajectory` +
   `GripperCommand` actions the driver already serves. Little new motion code; export is free.
2. MoveIt plan per step with chained start states. Better collision-aware paths, but straight-line
   moves need Cartesian planning for a 5-axis arm (fragile) and it duplicates the planner.
3. Frontend-only sequencing (send one plan/execute per step). Rejected: no whole-program preview,
   hold-to-move gaps between steps, timing races.

## Backend additions (app.py + new pure module `rv2aj_web/sequence.py`)

- Step format: `{type:'move', name, path:'joint'|'line', joints:[j1,j2,j3,j5,j6]}`,
  `{type:'grip', close:bool}`, `{type:'wait', seconds}`.
- `pose` (no control): joints -> flange pose, or X/Y/Z tool-down -> joints (IK, keeps J6/A rule
  used by "Move to point").
- `sequence_check` (no control, like `program_check`): validate steps, build MELFA (OVRD = current
  speed), plan from the current joints, collision-check (floor height optional), reply with per-step
  issues, durations, flange markers, preview frames tagged with their step, total time, export text.
- `sequence_run` (control + MoveIt + SIM/REAL): only the latest check, younger than 120 s, same
  speed, robot still at the checked start (0.5 deg), no errors, collisions checked; on REAL the hold
  must already be active. Runs moves / gripper / waits in order, streams `sequence_progress`, stops on
  STOP, hold release (servo OFF first, as today), browser disconnect, or a failed step.
- Hold monitor covers job `sequence` as well as `moving`.
- Straight moves on the real arm: the driver sends a curved joint path as MOVs every <= 15 deg, so
  a "straight" line is approximated with short stops (documented limitation of the serial driver).

## Frontend structure (builder's call)

`static/index.html` + `static/css/{tokens,base,app}.css` + `static/js/` ES modules:
`main.js` (wiring), `net.js`, `i18n.js` + `locales/{en,fr,ar}.js`, `theme.js`, `icons.js`
(Lucide paths, ISC), `ui.js` (toasts, helpers), `viewer.js`, and one module per panel
(`jog`, `move`, `gripper`, `program`, `workspace`, `log`, `header`). Fonts self-hosted:
Inter (OFL) and IBM Plex Sans Arabic (OFL). Server messages are translated client-side where a
known pattern matches; driver log lines stay in English.

## Visual system (builder's call)

- Mode: Operate. Standard controls; the world lends type, palette, density, one signature move.
- Light: cool porcelain ground (#EDF0F4 -> #E3E8EE), glass panels rgba(255,255,255,.72) + blur 24px,
  ink #15191F, secondary #5B6470, accent #0A66F5, go #19A15F, caution #C77700, stop #E0352B.
- Dark: graphite ground (#0E1114 -> #161B21), glass rgba(30,35,42,.66), ink #ECEFF3, accent #4C93FF.
- Type: Inter (UI, tabular numerals for every readout), IBM Plex Sans Arabic for Arabic, system
  monospace only for MELFA code and the log.
- Signature move: the **delta track** — each joint slider shows the live position as a tick and the
  target as the thumb, with the travel between them filled in accent, so "what will move, and by how
  much" reads at a glance; the same live-vs-target language marks modified joints and program steps.
- REAL mode: amber edge on the viewport + persistent E-stop reminder; STOP always top-right
  (top-left in RTL), red, largest control in the bar.
- Motion 150-250 ms, ease-out, state changes only; `prefers-reduced-motion` respected.
- Sliders and numbers stay left-to-right in Arabic (physical joint axes; Western digits).

## Left to the builder

Exact spacing, icon choice per control, translations wording, 3D lighting values.
