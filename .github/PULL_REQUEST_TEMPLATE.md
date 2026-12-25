## What and why

<!-- What does this change, and what problem does it solve? Link the issue, for example "Fixes #123". -->

## How it was tested

<!-- Which tasks you ran in simulation, in which world, and how each one ended. -->

## Checklist

- [ ] `python -m compileall -q tiago_exam/scripts tiago_exam/launch` passes, and `package.xml` and the YAML files still parse (the checks CI runs)
- [ ] `colcon build --symlink-install` succeeds in `~/tiago_ws`
- [ ] Each affected task was run end to end in simulation (say which task, which world, and how it ended)
- [ ] No map coordinates added to the source; stations and cubes are still found from their markers
- [ ] Documentation updated (README / `docs/`) if behaviour changed
- [ ] Files from other projects keep their licence and are listed in `NOTICE`
- [ ] No course material (assignment, slides, `group26` world) is included
