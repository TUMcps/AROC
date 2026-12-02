<a href="https://tumcps.github.io/AROC/">
  <img src="https://tumcps.github.io/AROC/data/images/ArocLogo.svg" alt="AROC" width="300">
</a>

# A MATLAB Toolbox for Reachset Optimal Control

[Website](https://tumcps.github.io/AROC/) ·
[2026 download](https://tumcps.github.io/AROC/data/AROC_2026.zip) ·
[Manual](https://tumcps.github.io/AROC/manual/) ·
[Animated examples](https://tumcps.github.io/AROC/#examples)

**AROC** synthesizes controllers for reach-avoid problems with bounded disturbances and measurement errors. It uses [CORA](https://tumcps.github.io/CORA/) to compute reachable sets and verify that the controlled system respects state and input constraints while reaching a target.

## Features

- **Motion primitive based control.** Synthesize and verify feedback controllers offline for reusable maneuvers such as a vehicle turn.
- **Model predictive control.** Construct and verify predictive controllers online for linear and nonlinear systems.
- **Motion planning.** Connect compatible maneuvers through a maneuver automaton. The toolbox includes interfaces for CommonRoad and CommonOcean scenarios.
- **Safe terminal regions.** Compute regions from which a feedback controller can steer the system safely toward an equilibrium. These regions can serve as terminal constraints in model predictive control.
- **Conformant synthesis.** Use measured trajectories to fit uncertainty bounds so that the model's reachable outputs enclose the observed behavior.

## Installation

1. [Download AROC 2026](https://tumcps.github.io/AROC/data/AROC_2026.zip) or clone this repository. Add the AROC folder and its subfolders to the MATLAB path with `addpath(genpath('path_to_AROC'))`.
2. Follow Section 1.2 of the [AROC 2026 Manual (PDF)](https://tumcps.github.io/AROC/data/archive/manual/Aroc2026Manual.pdf) to install CORA, YALMIP, CasADi, and the solver required by your method. The 2026 release was prepared with MATLAB R2025b.
3. Check the dependencies in MATLAB with `checkAROCdependencies`. Run `runUnitTests` to check the toolbox once the dependencies are installed.

## Examples

Try the linear MPC example in MATLAB with a licensed MOSEK installation and Control System Toolbox.

```matlab
example_linSysMPC_doubleIntegrator
```

| Example | What it shows | Resources |
| --- | --- | --- |
| Car turning maneuver | Reachable sets and simulated trajectories for an optimization-based right turn | [Animation](https://tumcps.github.io/AROC/pages/optimization-based-control/index.html#animation) · [MATLAB script](examples/optimizationBasedControl/example_optBasedContr_car.m) |
| Stirred tank reactor | Reachset MPC for nonlinear reactor dynamics | [Animation](https://tumcps.github.io/AROC/pages/model-predictive-control/index.html#stirredtankreactor) · [MATLAB script](examples/reachsetMPC/example_reachsetMPC_stirredTankReactor1.m) |
| Vehicle platoon | Conformant synthesis of uncertainty bounds from vehicle trajectory data | [Animation](https://tumcps.github.io/AROC/pages/conformant-synthesis/index.html#animation) · [MATLAB script](examples/conformantSynthesis/example_conformantSynthesis_platoon.m) |

## Repository structure

| Directory | Contents |
| --- | --- |
| [`algorithms/`](algorithms/) | Motion primitive control and model predictive control |
| [`auxiliary/`](auxiliary/) | Shared MATLAB utilities |
| [`benchmarks/`](benchmarks/) | Benchmark systems and parameters |
| [`classes/`](classes/) | Controllers, maneuver automata, and result objects |
| [`conformance/`](conformance/) | Conformant synthesis algorithms and measurement data |
| [`documentation/`](documentation/) | MATLAB toolbox documentation |
| [`examples/`](examples/) | Runnable MATLAB examples by method |
| [`terminalRegion/`](terminalRegion/) | Algorithms and classes for terminal region computation |
| [`unitTests/`](unitTests/) | Toolbox tests |

## Citation and license

If you use AROC in your research, please cite N. Kochdumper, F. Gruber, B. Schürmann, V. Gaßmann, M. Klischat, and M. Althoff, [*AROC: A Toolbox for Automated Reachset Optimal Controller Synthesis*](https://mediatum.ub.tum.de/doc/1615633/1615633.pdf), HSCC 2021. DOI 10.1145/3447928.3456703.

AROC is released under the [GNU General Public License v3.0](LICENSE). For software questions and bug reports, use [GitHub Issues](https://github.com/TUMcps/AROC/issues).
