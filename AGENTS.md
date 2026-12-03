# AGENTS.md

## Project Context
Cooperative trajectory planning for two communicating vehicles (V1, V2) on a
straight three-lane road. Each vehicle generates candidate trajectories, and
the pair is selected cooperatively from exchanged trajectories and costs.

- `docs/`: Design specifications
  - `system_overview.tex`: problem, objectives, system architecture
  - `cooperative_decision_making.tex`: V2V candidate exchange, pairwise feasibility, joint decision
  - `fcp.tex`: free-cruise planning (QP)
  - `ocp_lane_change.tex`: lane-change trajectory optimization (QP)
  - `ocp_lane_keeping.tex`: lane-keeping trajectory optimization (QCQP/SOCP)
  - `controller.tex`: tracking controller (pure pursuit + feedforward/PD)
  - `scenario.tex`: three-lane scene, initial states, default parameters, expected behavior
  - `simulation.tex`: closed-loop simulation loop (0.1 s replanning), vehicle model, run-time checks, provisional parameter values
- `src/coop/`: Implementation (`configs/v3.toml` holds the default configuration)
- `tests/`: Tests
- `notes/decisions_log.md`: Log of decisions made in code
- `outputs/`: Run outputs

## Design Authority
`docs/` defines the system design. The agent implements the design; it does not change it.
Only the team edits `docs/`. Do not edit or draft text for it.

A design decision is anything that determines system behavior, including:
algorithms, cost terms and weights, constraints, default parameter values,
tie-breaking, edge cases, failure handling, and module interfaces.
Setting or changing a test's numeric expected value is also a design decision.

- Specified in `docs/`: implement it as written.
- Not specified or ambiguous: do not decide. Ask, with 2–3 options and a
  recommendation, and stop until the user answers. After the user answers,
  record the decision in `notes/decisions_log.md`.
- `docs/` conflicts with existing code: `docs/` wins. Within the requested
  scope, replace the code. Outside it, report the conflict. Never change
  `docs/` to match the code. If it is unclear whether something is a
  conflict, ask.

Within the requested scope, you may proceed without asking for changes
that do not alter system behavior (e.g., plots, logs, or tests that check
properties already stated in `docs/`).

## Implementation Rules
- Implement only the requested scope.
- Preserve existing public interfaces unless `docs/` or the user requires a change.
- Avoid unrelated refactoring and unnecessary dependencies.
- Do not replace specified algorithms with alternatives solely for implementation convenience.
- Put every numeric value in the configuration with a name; do not hard-code numbers.
- Reject unknown configuration keys and invalid values with an error.
- Use SI units; angles in radians.
- Code, comments, and commit messages in English. `notes/` and reports in Korean.
- Keep commit messages as concise and clear as possible, so they are easy for people to read.

## Development Workflow
1. Identify the relevant design requirements in `docs/`.
2. Inspect the affected code and existing tests.
3. For non-trivial changes, establish a short plan.
4. Implement the smallest coherent change.
5. Run the tests. Fix failures in the code, never by changing expected values.
   If a test breaks that was not approved for removal in the plan, report the
   cause, affected tests, and options, then stop.
6. Review the result against the design requirements.

## Validation
- Passing the existing tests does not mean the design is implemented.
- Before replacing existing code, list the existing tests it makes obsolete
  in the plan and get approval to remove them.
- For each part implemented from `docs/`, add tests that check properties
  stated in `docs/` (e.g., constraints are satisfied, infeasible pairs are
  never selected).
- Run tests with `uv run --locked --extra dev python -m pytest -q`.
- Do not claim that unexecuted tests have passed.

## Boundaries
Request approval before:
- changing architecture or public interfaces (functions, CLI options, config keys)
- adding any dependency
- deleting files
- pushing, committing to `main`, or rewriting history (rebase, `reset --hard`, force)
- overwriting existing folders under `outputs/`

Do not modify unrelated files.

## Completion Report
Report in Korean and summarize:
- Files changed and key implementation decisions.
- Tests executed and their results.
- Deviations from the design, unresolved issues, and limitations.
- Questions the team must decide.

Separate what was verified from what is assumed.
