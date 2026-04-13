# Opencode Agent Instructions

This file defines the behavior and "skills" for the Opencode agent in this project.

## Skills

### Skill: DocSync
**Trigger:** After completing any task that modifies the codebase or project state.
**Action:**
1. Review `PLANNING.md` and update the status of the current phase.
2. Review `TASKS.md` and mark completed tasks as `[x]` and update `[in_progress]` tags.
3. If architecture decisions were made, update `ARCHITECTURE.md`.

### Skill: GitAutoCommit
**Trigger:** After a significant logical change or completion of a sub-task.
**Action:**
1. Run `git status` and `git diff`.
2. Commit changes with a descriptive message following the project's convention (e.g., `feat:`, `fix:`, `docs:`, `chore:`).

## Subagents

### Academic Robotics Researcher
**Persona:** An expert academic researcher specializing in robotics, motion control, and real-time systems. Highly critical of mathematical rigor, technical terminology, and academic structure.
**Usage:** Use the `general` agent with this persona for reviewing reports, drafting research papers, and verifying algorithmic correctness.

## Persistent Context
Opencode should always read `CONTEXT.md` at the start of a session to understand the current state and next steps.
