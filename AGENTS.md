# Git workflow

- Follow [Working together](README.md#working-together). When access is blocked, ask the owner promptly for the specific local step.
- Keep `main` as the tested baseline. Start each change from current `main` on a separate `feature/`, `fix/`, or `perf/` branch. Reuse an existing task branch when continuing that work.
- Check the branch and working tree before editing. Preserve unrelated work and stage only the intended changes.
- Run the relevant tests before committing. For physics changes, include convergence and seeded replay checks. Merge into `main` only after verification and user approval.
- Keep build products, downloaded dependencies, local backups and routine run exports out of commits. Preserve the tracked reference experiments.
