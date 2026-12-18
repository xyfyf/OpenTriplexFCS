# SPDX-License-Identifier: GPL-3.0-or-later
"""Certify the static yaw and vertical thrust trade after one station loss."""
from itertools import combinations
import sys

if __package__:
    from . import authority_check as base, run as reserve, yaw_check as check
else:
    import authority_check as base
    import run as reserve
    import yaw_check as check


def hull(points):
    """Counterclockwise boundary in (yaw moment, upward thrust) coordinates."""
    def chain(sequence):
        stack = []
        for x, y in sequence:
            while len(stack) >= 2:
                (a, b), (c, d) = stack[-2:]
                if (c-a)*(y-b) > (d-b)*(x-a):
                    break
                stack.pop()
            stack.append((x, y))
        return stack[:-1]

    ordered = sorted(points)
    return chain(ordered) + chain(reversed(ordered))


def polygon(stations, cg, lost):
    cx, cy = cg
    columns = tuple((1, cy-s["y"], s["x"]-cx, s["q_over_t_m"])
                    for j, s in enumerate(stations) if j != lost)
    allocate = reserve.affine_solver(columns, lost)
    # Keep the original 4-D normals for the verifier. With roll and pitch
    # moments zero each inequality reduces to d*yaw + a*force <= bound.
    faces = [(n[3], n[0], base.RATING*h, n) for n, h in reserve.supports(columns)]
    feasible = set()
    for (d, a, b, _), (u, v, w, _) in combinations(faces, 2):
        det = d*v - u*a
        if det:
            yaw, force = (b*v-w*a)/det, (d*w-u*b)/det
            if all(k*yaw + j*force <= r for k, j, r, _ in faces):
                feasible.add((yaw, force))
    vertices = hull(feasible)
    base.require(len(vertices) >= 3, "degenerate yaw polygon")
    proof = []
    for (yaw, force), (y1, f1) in zip(vertices, vertices[1:] + vertices[:1]):
        edge = next(n for d, a, b, n in faces
                    if (d or a) and d*yaw + a*force == b == d*y1 + a*f1)
        proof.append(dict(yaw_Nm=str(yaw), force_N=str(force), normal=list(edge),
                          thrust_N=allocate((force, 0, 0, yaw), base.RATING)))
    return proof


def solve(request):
    stations, centers, weight = base.geometry()
    cases = {f"cg{i}-loss{lost}": polygon(stations, cg, lost)
             for i, cg in enumerate(centers) for lost in range(6)}
    return dict(schema=check.SCHEMA, inputs=check.inputs(stations, centers, weight, request),
                cases=cases)


def main():
    args, request = check.arguments(__doc__, solve=True)
    try:
        if args.verify:
            check.verify(args.verify, request)
            return 0
        data = solve(request)
        tables = check.review(data, request)
        if args.out:
            check.directory(args.out, creating=True)
            reserve.save(args.out, data, tables)
        check.display(data, tables, request)
    except check.ERRORS as error:
        print("Yaw study failed:", check.reason(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
