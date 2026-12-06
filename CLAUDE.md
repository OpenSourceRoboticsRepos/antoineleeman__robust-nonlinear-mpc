# CLAUDE.md

Companion code of Leeman, Koehler, Zeilinger, "Guaranteed Robust Nonlinear MPC via Disturbance
Feedback" (ICRA 2026, arXiv:2509.18760). Robust nonlinear tube MPC via System Level Synthesis
(disturbance-feedback gains Phi_x, Phi_u): an SCP / RTI outer loop linearizes the dynamics
(CasADi Jacobians), and the inner "fast-SLS" solver alternates a nominal QP (OSQP, C-codegen
extension for speed) with Riccati column updates of the disturbance feedback (Numba JIT) that give
the constraint back-offs (tube half-widths). Systems: pendulum/cart-pole (4,1), quadrotor (12,4),
rocket with steerable thrust (17,4). Pure Python 3.11-3.13, no ROS, no GPU.

## Build / install

```bash
pip install -e ".[dev]"            # deps pinned in requirements.txt; dev = pytest, cvxpy (Clarabel)
rnmpc build-fast pendulum          # OSQP C-codegen -> build/osqp_fast, pip-installs osqp_generated
                                   # (needs gcc + CMake; CMake FetchContent clones pybind11 v2.13.6)
```

The compiled solver is a single global slot (`build/osqp_fast`) and is specific to one system AND
one horizon N (`--smoke-test` = N=3, default N=15). Rebuild before running another system / N.
`--stock-osqp` uses the pure-Python OSQP wheel instead (same results, slower).

## Run

```bash
rnmpc <pendulum|quadrotor|rocket|rocket-compare> --run [--N k] [--smoke-test]   # simulate, save .npz
rnmpc <system>                                                                   # plot latest .npz
python expe/main_solve_times_summary.py [--run]                                  # timing breakdown plot
pytest -q; RNMPC_FAST_TESTS=1 pytest tests/test_backend_equivalence.py; RNMPC_QP_CODEGEN=1 pytest tests/test_qp_jit.py
```

Outputs go to `results/<name>/` (npz + png). Use `MPLBACKEND=Agg` headless.

## Architecture

- `dyn/` models (`Model` base with RK4 `ddyn`, box constraints `G=[I;-I]`, `g`), `LTV` wrapper.
- `solver/SCP_SLS_jit.py` SCP outer loop (rti iterations, timings `t_jac_ms`, `t_qp_ms`,
  `t_backward_ms`); `solver/fast_SLS_jit.py` fast-SLS (Riccati + back-offs, Numba);
  `solver/qp_jit.py` QP assembly + OSQP codegen export; `solver/osqp_backend.py` backend
  selection; `solver/build_fast.py` codegen+compile; `solver/nlp*.py` IPOPT NLPs (nominal and the
  soft-constrained baseline used in rocket-compare).
- `expe/` one closed-loop script per system (`generate()` / `plot()`), `rnmpc_cli.py` dispatcher.
- `tests/` smoke tests, backend equivalence, cross-validation against cvxpy/Clarabel and IPOPT oracles.

## Docker (replication)

- `Dockerfile` (python:3.11-slim-bookworm + build-essential/cmake/git, pinned requirements, dev
  extras), `.dockerignore`, `docker/run_demo.sh` (default CMD), `docker/analyze_results.py`.
- `docker build --progress=plain -t osrr/antoineleeman__robust-nonlinear-mpc:demo .`
- `docker run --rm --name osrr_rnmpc --cpus=3 -v $PWD/results_docker:/work/results osrr/antoineleeman__robust-nonlinear-mpc:demo`
  runs tests, all four experiments at N=15 (+ N=30/40 timing sweep), saves plots, prints the
  tube-containment / constraint / timing / cost summary and `[demo] RESULT: PASS|FAIL`.
  `-e DEMO_SMOKE=1` for a quick N=3 check; `-e DEMO_TESTS=0`, `-e DEMO_SWEEP=0` to skip parts.
- Only open solvers: OSQP, IPOPT (MUMPS, bundled with casadi), Clarabel.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/antoineleeman__robust-nonlinear-mpc:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/antoineleeman__robust-nonlinear-mpc:demo osrr/antoineleeman__robust-nonlinear-mpc:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
