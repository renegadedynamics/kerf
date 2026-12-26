### Fixed: simplifying a drilled or joined ring lost its seams (lane SML)

- **Fixed: `Simplify`, alone or in a Boolean, could turn a ring inside out** (decisions 86901 to 86903). Merging the faces
  or edges of a solid with a torus, or another surface closed both ways, could shift its seams or drop them: a ring drilled
  clear of its seams came back with a volume of -834.02 for 809.27. With `CheckResult` off nothing said so. The seams are
  now kept, or made again where the merged face needs them.
- **Fixed: a simplified solid is always checked against the one it was made from** (decision 86904). Where the faces cover
  a different area and the volume differs, or a solid is inside out, `Simplify` fails with `healing.simplify-failed`, and
  a Boolean gives its result unsimplified with the warning `boolean.not-simplified`.
- **Results change:** pieces of a ring joined and drilled come back as one face where they were wrong. `Simplify` of a
  solid that is itself inside out is refused: reverse it first.
- **Cost:** none measurable in a Boolean. `Simplify` alone with `CheckResult` off takes 1.1 to 1.35 times as long on
  ordinary parts (0.07 to 0.35 ms more), and up to 6.7 times where a face is elliptic or a spline (up to 1.5 ms more).
- **Known misses:** of 6,000 random solids, 4 are refused by the check where the merging itself is still wrong (they were
  silently wrong before), 1 is refused with "Courbes non jointives" as before, and 1 comes back invalid with the right volume
  when `CheckResult` is off. An oval bar less a ring of 10 by 2 that crosses it also comes back invalid with the right volume,
  as before; with `CheckResult` on both are refused.
