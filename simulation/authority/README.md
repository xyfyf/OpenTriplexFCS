# Static moment reserve after station loss

[简体中文](README.zh-CN.md) · [Simulation guide](../README.md) · [Yaw and lift](Yaw.md) · [Descent trials](../descent/README.md) · [Station-loss timing](../sensitivity/README.md) · [Earlier static bounds](../../docs/v011/data/authority.csv)

**The separate roll, pitch and yaw tests can all pass while a simultaneous demand fails.** In the synthetic model, lose station 0 with the CG at the geometric origin. At a 7,000 N limit per surviving station and 2,000 kg, all six individual signed demands below are feasible. One combined demand exceeds the available upward force by 34.996429 N. At the reference 2,400 kg, even zero-moment hover is impossible.

## Reproduce

Use Python 3.10+ and the standard library from the repository root. The first two commands run the complete check without writing results. The last two produce a local evidence directory and independently verify it. Choose a new directory outside the repository.

```sh
python -B simulation/authority/run.py
python -B -m unittest discover -s simulation/authority -v
python -B simulation/authority/run.py --out ../ot-authority
python -B simulation/authority/authority_check.py ../ot-authority
```

`run.py --verify ../ot-authority` also invokes the checker without solving. An error returns a nonzero exit code. The [checker](authority_check.py) has no dependency on the [solver](run.py) or the [earlier sizing tool](../../tools/authority11.py).

The two tested environments produced byte-identical results. Times in seconds are medians of three fresh Python processes including interpreter startup, with Linux already running. These local timings cover the original ten reserve tests. Discovery also runs the separate yaw study tests.

| Host | Full check, no files | Independent check | 10 tests |
| --- | ---: | ---: | ---: |
| Windows, Python 3.12.14 | 0.221 | 0.116 | 0.522 |
| Linux on WSL, Python 3.12.3 | 0.224 | 0.136 | 0.519 |

## What the reserve means

Use the [six stations, five CG offsets and gravity](../../engineering/config/geometry.json) with the [2,400 kg reference plant](../../runtime/src/tilt_plant11.cpp). The 2,500 kg field in the geometry file belongs to an earlier study. Gravity is 9.80665 m/s². All rotors point vertically in still air, the body is level at zero angular rate, and the failed station has lost all actual thrust. Each other station independently supplies any thrust from 0 to the same limit `C`. The original plant caps this at 7,000 N. Larger values here are hypothetical sizing comparisons.

Let `F` be total upward thrust and `(L, M, N)` be rotor moments in forward-right-down axes. External disturbances to be balanced have the opposite signs. With [diagonal inertias](../../runtime/src/tilt_internal.h) of 4,800, 6,200 and 8,700 kg·m², an illustrative scale of 0.02 rad/s² gives moment magnitudes **96, 124 and 174 N·m**. This scale is a study choice, independent of the runtime allocation error thresholds.

| Test at a common F | Required moment vectors | Maximum F at C = 7,000 N | Minimum C at 2,400 kg |
| --- | --- | ---: | ---: |
| Trim | (0, 0, 0) | 21,000.000000 N | 7,845.320000 N |
| One axis at a time | Six signed endpoints, other components zero | 19,718.303571 N | 8,272.552143 N |
| All three at once | All eight corners (±96, ±124, ±174) | 19,578.303571 N | 8,319.218810 N |

The table applies to station 0 lost at the origin CG. Each vector may use its own thrust allocation. Convex combinations of the eight allocations cover the entire box at the same total thrust. Six axis endpoints alone only guarantee their convex hull.

### Check the counterexample by hand

For this station and CG, eliminating the surviving thrusts gives

```text
112 F + 60 L + 80 M − 825 N = 336 T1 − 6 T3 ≤ 336 C
```

The moment coefficients have units of inverse metres. All thrusts are in N. At zero moments, `(0, 7000, 3500, 0, 7000, 3500)` in station order attains the bound. The largest extra term in the six individual tests is `825 × 174`. The corner `(+96, +124, −174)` adds `60 × 96 + 80 × 124` on top of that. This reduces maximum upward thrust by another **140 N**.

At 2,000 kg the required thrust is 19,613.3 N. To verify feasibility at this precise force, the [test](test_authority.py) subtracts `(19718.303571… − 19613.3) / 6` times `(0, 2, 1, 0, 2, 1)` from every separate-axis solution, using exact fractions. The six modified solutions obey every limit and retain the requested moments. The inequality excludes the combined corner. At 2,100 kg, 20,593.965 N still permits trim but exceeds both reserve bounds. These results do not predict the duration of a simulated hold.

At 2,400 kg and a hypothetical 8,300 N rating, the largest symmetric scale is 0.021285 rad/s² for separate axes and 0.019189 rad/s² for the simultaneous box. Only the former meets the example target.

## What changes across stations and CGs

The 30 equally listed cases combine each single station loss with each specified CG. These counts have no probability interpretation.

| Healthy rating N | Trim | Separate axes | Simultaneous box |
| ---: | ---: | ---: | ---: |
| 7,000 | 2 | 2 | 2 |
| 7,845.32 | 20 | 8 | 6 |
| 8,000 | 20 | 16 | 16 |
| 8,300 | 24 | 20 | 18 |
| 8,500 | 26 | 20 | 20 |
| 9,000 | 28 | 28 | 28 |
| 9,200 | 30 | 28 | 28 |
| 9,300 | 30 | 30 | 30 |

With CG offset (−0.12, 0) m, losing station 2 or 5 sets the largest required rating. The earlier trim value of 9,190.232 N rises to 9,249.279619 N with the example box. The same pitch constraint limits both reserve tests there. The 30 published station bounds agree exactly. The checker allows half a unit in the last printed decimal of the two rounded sizing columns.

## Evidence and limits

Each surviving station contributes `bᵢ = (1, cg_y − yᵢ, xᵢ − cg_x, kᵢ)` per newton. The fourth entry is the fixed signed reaction coefficient. All attainable vectors form the sum of five line segments `[0, C] bᵢ`. The solver enumerates normals perpendicular to triples of independent generators using signed minors. For any normal `n`, every attainable vector `w = (F, L, M, N)` satisfies

```text
n · w ≤ C Σ max(0, n · bᵢ)
```

The solver finds a limiting direction and uses separate row reduction with one free thrust to construct an allocation for every requested vector. The checker recomputes the forces, moments, station limits and supporting equality with exact fractions. A strict improvement must violate that equality in the indicated direction. This proof works without trusting the enumeration order or completeness. There are **318 certified optima and 1,206 allocations**.

- `certificates.json` contains the inputs, direction order and exact proofs. Each proof gives its scalar `value`, a `normal`, the `binding` direction and one six-entry `thrust_N` row per requested vector. Individual axis values are positive magnitudes in rad/s², with the sign in the key.
- `summary.csv` lists the three force limits at 7,000 N and three rating thresholds at 2,400 kg. Trim rating follows by linear scaling of the zero-moment problem. At 8,300 N it also lists signed-direction moment magnitudes in N·m and the two symmetric reserve scales. Blank fields mean no trim at that rating.
- `coverage.csv` counts exact rating comparisons before rounding. The checker regenerates both CSV files from the proofs. Verification establishes mathematical consistency with the local inputs. Files are unsigned.

The model allows instantaneous redistribution. It omits transient thrust decay, tilt, rotor interactions, aerodynamic support, electrical and thermal coupling, sensor faults and control dynamics. The example box establishes no dynamic recovery, safety margin or hardware rating.
