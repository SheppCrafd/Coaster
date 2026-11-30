# Contributing to Coaster

Thanks for helping improve Coaster. Keep changes focused, documented, and reproducible.

## Before opening a pull request

1. Create a focused branch from `main`.
2. Run the relevant tests. For the complete Python suite:

   ```bash
   python -m unittest discover -s tests
   ```

3. Regenerate any derived map or model assets affected by your change.
4. Update the relevant guide, command example, and inline documentation in the same change.

## Change guidelines

- Keep robot, simulator, and hardware dimensions aligned through `hardware/params.py` and the
  corresponding verification scripts.
- Preserve the shared control stack between hardware and simulation.
- Keep public documentation factual, reproducible, and free of local test history.
- Do not commit generated logs, run data, virtual environments, editor backups, or large build
  outputs. The repository `.gitignore` lists the supported local-output paths.

## Pull requests

Explain the user-visible result, the files changed, and the verification performed. Include a
short video or screenshot for changes to the physical design or RANGE 3D viewer when practical.
