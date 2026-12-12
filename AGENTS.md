# Working in galactic_ws

## Begin every session

1. Read [HANDOFF.md](HANDOFF.md) first, before planning work. Then check
   the actual workspace with `pwd`, `git status -sb`, `git branch -vv`,
   `git log -4 --oneline` and `git diff --stat`. Check staged and untracked
   work as well. Inspect the files relevant to today's request. Verify any
   runtime state you rely on instead of assuming a previous process survived.
2. Start a short conversation with the user. Summarize what worked last
   session, what is still experimental, any changes since the handoff, and
   the proposed outcome and first check for today. Ask what they want to
   achieve if they haven't already specified it. Respect requests to work
   step by step and wait for feedback.
3. The user prefers to run commands personally unless they ask you to act.
   Label each command by location (laptop, Docker shell or Pi), give one
   manageable step at a time and explain the expected result. When asked to
   investigate or implement, work within that scope. Conversation-only means
   no implementation. Read-only startup checks are part of the session routine.

## Project rules

- Work in `~/galactic_ws`. Save to **develop4** on
  [VelissariosVVS/hanoi_robot_ws](https://github.com/VelissariosVVS/hanoi_robot_ws).
  Check the branch and divergence first. Preserve existing work. Stage only
  the intended files and push validated changes without force. Verify the
  remote commit. SSH worked when HTTPS lacked credentials.
- Keep changes small. Reuse the myArm and Thor geometry, calibration and
  existing workflows. Explain assumptions and experimental changes.
- Default to offline simulation. Do not assume lab access or send hardware
  commands without an explicit request. Keep the Galactic Docker environment
  separate from host ROS. Use the laptop's local Python environment for MuJoCo.
- Keep mock execution, MTC planning, MuJoCo contact tests and physical tests
  distinct in reports. State exactly what ran, what passed and what remains.
- At session end, refresh `HANDOFF.md` with the date, verified outcomes,
  open issues, uncommitted changes, useful paths and the recommended first
  step. Keep `ACTIVE_WORKFLOW.md` for operating procedures. Avoid committing
  generated output, credentials, virtual environments or local camera frames.
