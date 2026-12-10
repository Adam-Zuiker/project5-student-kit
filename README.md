# Project 5 (Motion Planning, extra credit) — student kit

Everything you need for Project 5, without the rest of the course repo.

Project 5 is an extra-credit project with no checkpoint.

**Dates:** released Wed Dec 2, 2026; the project is due **Mon Dec 14, 2026**.

- **`docs/PROJECT5_MOTION_PLANNING.md`**: start here. This is the assignment handout: overview,
  learning goals, the 2-D planner (Part A), configuration-space planning and collision checking
  (Part B), implementation advice, and how you are graded.
- **`spec/MOTION_API.md`**: the exact contract. It covers the 2-D planner `/plan_path_2d` (which
  needs no robot description), the parameter server and `robot_description` (the same as in
  Projects 3 and 4, restated in full), configurations and the planning scene, state validity
  (what makes a path point valid), `/plan_motion`, and what `make run` must start.
- **`spec/ROBOT_DESCRIPTION.md`**: the URDF rules (the same as in Projects 3 and 4, plus each
  link's collision shape): which descriptions are valid, which elements and attributes are read,
  the defaults, and the kinematic conventions.
- **`spec/ROSBRIDGE_PROTOCOL.md`**: the course's TCP/JSON rosbridge protocol on `127.0.0.1:9095`,
  the same one your Project 1 gateway speaks. Your gateway must accept lines of at least 1 MiB,
  and its service-call timeout must be longer than your slowest plan (see
  `spec/MOTION_API.md`).
- **`starter/`**: four alternative starting points (`c/`, `cpp/`, `python/`, `rust/`). Choose
  **one**. Each is a placeholder: a `Makefile` (`build`, `run`, `clean`, `test`), a `main`
  program that prints a `TODO` line, a small example of reading a URDF with that language's
  bundled XML parser, and a `tests/` folder for your own tests. The starters include no
  middleware and no nodes: bring your Project 1 middleware and your Project 3 parameter server,
  URDF reader and forward kinematics, and write the collision checker and the planners yourself.
  See `starter/README.md`.
- **`make_submission.sh`**: once your chosen starter directory builds and runs, run
  `./make_submission.sh <c|cpp|python|rust>` (or `./make_submission.sh path/to/your/project` for
  a project you keep elsewhere) to produce a correctly shaped `submission.tar.gz`. Its `Makefile`
  is at the archive root, which is what the autograder expects. If your unzip tool dropped the
  execute bit, run it as `bash make_submission.sh ...`.

The kit ships no robot description and no planning worlds. `/plan_path_2d` needs neither: every
2-D problem arrives in its request. For `/plan_motion`, start from the example arm in
`spec/ROBOT_DESCRIPTION.md`, then write small URDFs of your own (a box link, a cylinder under a
rotated geometry origin, a continuous joint, a fixed joint inside the chain) and scenes of your
own made of spheres. Real robots' published URDF files are valid descriptions too, as long as
their collision geometry is boxes, cylinders and spheres.
