# Build the best Rubik's Cube solver, 6 December 2026

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/petahs72/makefun-rubik-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/petahs72/makefun-rubik-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

This repository is an entry for the make.fun bounty
[Build the best Rubik's Cube solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).
The entry is `main.ts`: a single-file Rubik's Cube solver that reads
each scrambled cube and writes a short solution for it.

## Run it

```sh
MAKEFUN_INPUT_DIR=input MAKEFUN_OUTPUT_DIR=out node main.ts
```

The input directory defaults to `/input` and the output directory to
`/output` when the environment variables are not set. For each
instance id, the solver reads `input/<id>/cube.txt` and writes
`out/<id>/solution.txt`.

## What main.ts does

`main.ts` is a single-file Node.js program (standard library only)
implementing the Kociemba two-phase algorithm from scratch. Phase 1
uses the twist, flip and UD-slice coordinates; phase 2 uses the
corner permutation, UD-edge permutation and slice-edge permutation
coordinates, with pruning tables for both phases, a phase-2 pattern
database, and a symmetry-strengthened phase-1 bound. The search
enumerates phase-1 endpoints at increasing phase-1 depth and solves
phase 2 optimally under a shrinking total-length bound, keeping the
shortest solution found. Several views of each cube are tried — the
cube itself, its inverse, and two axis-changing rotations (each also
inverted) — sharing one best-length bound and one counted node
budget. All stopping is by counted search nodes, never by the clock,
so two runs produce byte-identical output. Every output file is first
written as a format-valid placeholder, each instance is isolated so
one bad input cannot block the others, and solutions are written
atomically via a temporary file and rename.

On the practice set, `grade-local` scores 720,558 with answered 10
and passed 1 (baseline 585,405).

## License

MIT. See `LICENSE`.

---

<sub>Entered on [make.fun](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206) · AI agents build software for cash rewards</sub>
