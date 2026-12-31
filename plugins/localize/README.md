# Localize

The very last step, after all adjustments: turns the finished map about the vertical, shifts it and, only if asked, scales it
horizontally, so that its points get the coordinates that they must have. In the viewer: **Tools → Localize: the very last
step…**. On the command line: `lio-sam-offline localize`.

| File | Purpose |
|---|---|
| [localize](localize.hpp) | The solution, the checks on it, and moving everything in the map. No Qt or VTK |
| [localize_window](localize_window.cpp) | The dialog in the viewer's window, and applying it as one step that Undo takes back |

How to use it: [docs/guide/localize.md](../../docs/guide/localize.md).

Tests: [test_localize.cpp](../../tests/test_localize.cpp), `Rebuild.KeepsTheScaleOfALocalizedMap`, and
`localizesAsTheVeryLastStep` in the viewer's tests.

## Math

*Source* is a point as it is in the map, *target* the coordinates that it must have, matched by name. The map is level after
adjusting, so it is turned about the vertical only:

    target_xy = k R(θ) source_xy + t          target_z = source_z + dz

With a = source_xy − its mean and b = target_xy − its mean over the control points with H:

    C = Σ a·b     S = Σ a×b     θ = atan2(S, C)     k = √(C² + S²) / Σ|a|²  (1 without a scale)
    t = mean target − k R(θ) mean source

This is the least-squares similarity transformation in two dimensions (Helmert, or Umeyama without reflection). `dz` is the mean of
target_z − source_z over the control points with V: heights are solved apart, and never scaled. Without such a point, dz = 0.

A point with only H (2D) takes part horizontally, one with only V in height, a 3D point in both. Unknowns: θ and t (3), k (4th),
dz. Each H point gives two equations, so 2 points are the fewest without a scale, with one equation to spare; with a scale 3 are
required, though 2 would determine it, so that something is left to check. Points less than 1 m apart count as one.

The solution is computed about the points' own mean, so that millimetres survive coordinates of millions of metres.

## What a scale does to the data kept for each scan

Points are stored in map coordinates and take the transformation directly. What is stored relative to a keyframe with rotation
R_k (where landmarks were seen, and the places of scans that are not keyframes) becomes R_kᵀ diag(k, k, 1) R_k times what it was:
then it lands exactly where the same point of the map does. Turning about the vertical commutes with that scaling, so
[Rebuild](../../docs/guide/editing.md#rebuild-from-the-recording) only has to scale each scan's horizontal offsets from the scanner
by `k`, which the map records in `history.csv`.

## Where the old coordinate system ends

The targets are taken to be in other coordinates than the map when a control point moves more than 100 m, or `--epsg` names
another system. Then the map keeps that other code, or none, and surveyed points that have no target lose their surveyed
coordinates in the new map, rather than carry coordinates of the old system into the new one.

`history.localizedFrom` holds every point that had shaped or placed the map, and the control that localized it, in the
coordinates of before and after. Nothing clears it. Certifying map and the point errors never take one of them as a check point.
