# How much lift does yaw balance cost?

[简体中文](Yaw.zh-CN.md) · [Moment reserve](README.md) · [Station-loss timing](../sensitivity/README.md)

**After station 0 fails, relaxing yaw balance leaves just 2.502 N above the weight of the 2,400 kg model.** With the CG at the origin and 7,000 N per healthy station, supporting the weight requires at least **+356.571345 N·m** of yaw moment. Without an opposing moment the body starts accelerating in yaw at about 0.041 rad/s². This allocation cannot maintain a stationary hover.

## Compare six losses

The [geometry](../../engineering/config/geometry.json) gives five CG offsets and six vertical thrust axes. We use the [reference plant](../../runtime/src/tilt_plant11.cpp) mass of 2,400 kg, so weight `W = 23,535.96 N`. The body is level at zero airspeed and angular rate. The lost station contributes zero, and each other thrust ranges independently from zero to `C`. Roll and pitch moments are zero about the CG. Positive yaw moment `N` acts about the down axis in forward-right-down coordinates. Here `F` is total upward thrust.

Each pair below has equal force bounds at the origin CG for `C = 7,000 N`. The signs in the last column follow station order. A limit lets the allocator choose either sign or zero.

| Lost station | Max F at N = 0 | Max F at abs(N) ≤ 174 | Max F at abs(N) ≤ 348 | Max F with free yaw | Nearest N to zero at F = W |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0 / 3 | 21,000.000 | 22,237.500 | 23,475.000 | 23,538.462 | +356.571345 / −356.571345 |
| 1 / 4 | 21,182.609 | 22,487.609 | 23,792.609 | 28,846.154 | +313.780174 / −313.780174 |
| 2 / 5 | 21,000.000 | 21,000.000 | 21,000.000 | 21,000.000 | Infeasible |

Forces are in N and moments in N·m. The 174 N·m scale comes from the [reserve example](README.md), and 348 N·m doubles it. Losing 2 or 5 leaves a 2,535.96 N deficit even with yaw unconstrained. Moving the CG to (+0.12, 0) m lets either of those losses support weight at zero yaw, while station 0 loss then leaves only 21,609.702 N even with free yaw.

Across all 30 CG and loss combinations the four columns of weight feasibility count **2, 8, 12, 18** at 7,000 N, **24, 28, 28, 28** at 8,300 N and **30, 30, 30, 30** at 9,200 N. Higher ratings are hypothetical. Counts describe this grid only.

## Run and check

Use Python 3.10+ from the repository root. The first command prints the default study. Choose new local evidence directories outside the repository.

```sh
python -B simulation/authority/yaw.py
python -B -m unittest discover -s simulation/authority -v
python -B simulation/authority/yaw.py --out ../ot-yaw
python -B simulation/authority/yaw_check.py ../ot-yaw
python -B simulation/authority/yaw.py --rating 7000 --fixed-yaw=-174 --yaw-limit 2451428/6875 --out ../ot-yaw-boundary
python -B simulation/authority/yaw_check.py ../ot-yaw-boundary --rating 7000 --fixed-yaw=-174 --yaw-limit 2451428/6875
```

Use decimals or fractions and repeat the query when verifying. `--rating` sets positive `C` (default 7000). `--fixed-yaw` asks for an exact signed moment (default +174). The separate `--yaw-limit` query bounds its absolute value (default 348). Both run on all 30 combinations. `yaw.py --verify DIRECTORY` also checks a saved study.

- `summary.csv` reports the feasible force interval for the fixed yaw, maxima for the bounded and free cases, and the signed yaw nearest zero at weight with six witness thrusts. Empty cells indicate infeasibility. `fixed_weight`, `limited_weight` and `weight_feasible` use exact fractions before rounding the display to six decimals.
- `coverage.csv` counts weight feasibility over the eight reference ratings, including a column for the requested yaw limit.
- `certificates.json` stores the geometry, query and exact polygons at 7,000 N. Multiplying all coordinates and thrusts by `C / 7000` gives the polygon at any positive rating.

**A force upper bound alone can mislead at fixed yaw.** At the origin, losing station 1 with `C = 8300` and `N = +1425` gives an attainable force interval of [718200/29, 726000/29] N. Even its lower endpoint, 24,765.517 N, exceeds weight. For station 0 at that rating, +1425 N·m lies outside the attainable yaw range. Under an absolute limit, reducing every thrust proportionally also reduces yaw, so an upper bound attained above weight suffices.

## Check by hand

For station 0 lost at the origin, the zero roll and pitch equations give two inequalities for every admissible thrust vector.

```text
812 F − 5775 N = 2394 T1 + 42 T4 ≤ 2436 C
  2 F +   25 N =    4 T2 +  4 T4 ≤    8 C
```

Their intersection gives `F = 306000/13` N at `N = 4640/13` N·m for `C = 7000`. The vector `(0, 7000, 7000, 22000/13, 7000, 11000/13)` attains both bounds. At `F = W` the first inequality requires `N ≥ 2451428/6875` N·m. The vector `(0, 7000, 3848103/550, 42266/25, 7000, 466823/550)` attains equality. The 348 N·m limit leaves a **60.96 N** deficit.

The [solver](yaw.py) intersects the [reserve tool’s](run.py) supporting planes with zero roll and pitch. Each of the 186 vertices has a six-thrust witness. Each outgoing edge has an integer normal for the full wrench. The [independent verifier](yaw_check.py) checks the wrench, bounds and orientation, verifies equality on both edge endpoints and strict inequality at all other vertices, and compares zero-yaw maxima with [published bounds](../../docs/v011/data/authority.csv). Convex combinations attain the polygon interior. Its edge inequalities exclude every exterior point. Cutting the polygon at fixed yaw or weight therefore gives the entire attainable interval. The [tests](test_yaw.py) separately enumerate allocations with three surviving thrusts at their bounds.

The analysis omits failure transients, tilt, aerodynamic support, rotor interaction, power or thermal coupling and control dynamics. It provides no descent, landing, recovery or hardware capability prediction.
