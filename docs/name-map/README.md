# The name map

Kerf's names, with where each came from: OCCT's for the kernel, build123d's for Kerf.Modeling. Made by unit R1 (the
public rename of 0.11.0) from the rename specification's part E; kept current by tests.

| File | What | Kept by |
|---|---|---|
| `public.tsv` | Every public Kerf name: type, enum, member, enum member, diagnostic (with its string) | `NameMapTests` in each layer |
| `packages.tsv` | Every package folder in `kernel/src`: OCCT's package and Kerf's namespace | by hand, with each package's rename after 1.0 |
| `renames/<release>.tsv` | Each release's public renames, old to new: `renames/0.11.0.tsv` is R1's | written with the release's renames |
| `internal/<Package>.tsv` | One per OCCT package, its internal names, OCCT's to Kerf's (after 1.0, as each package is renamed) | `kerf-rename apply --applied`, converted |

## Columns

`public.tsv` and `packages.tsv` have the columns `kerf`, `occt`, `build123d`, `kind`, `note`:

- **`kerf`**: the full Kerf name (`Kerf.Geometry.Point3D.DistanceSquaredTo`); a nested type's name with a dot.
- **`occt`**: `Class::Member` (`gp_Pnt::SquareDistance`), a class, or a package; empty where the name has no OCCT origin.
- **`build123d`**: the Python name, where there is one. A row marked `derived (verify)` was made from the name, not checked.
- **`kind`**: `type`, `enum`, `member`, `enum-member`, `diagnostic` (or `package`).
- **`note`**: a diagnostic's string (`code …`), `was …` for a renamed name, where a column was filled from, and `to fill`
  for a row a test added.

A lookup goes either way by filtering a column. One row per name keeps the file a stable diff.

`renames/<release>.tsv` has the rename specification's columns: `kind`, `old`, `new`, `note`.

## Kept current

`NameMapTests` (in `Kerf.Kernel.PublicApi.Tests`, `Kerf.Modeling.Tests` and `Kerf.Sketching.Tests`) fail when a public
name has no row, when a row names something no longer public, and when a diagnostic's row doesn't hold its string. Run
them with `KERF_API_UPDATE=1` to add the missing rows (marked `to fill`, for the `occt` and `build123d` columns to be
filled by hand) and remove the stale ones, as the public API baselines are updated; the map's diff is read beside theirs.
