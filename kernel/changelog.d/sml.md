### Fixed: simplifying a drilled or joined ring lost its seams (lane SML)

- **Fixed: `Simplify`, alone or in a Boolean, could turn a ring inside out** (decisions 86901 to 86903). Merging the faces
  or edges of a solid with a torus, or another surface closed both ways, could shift its seams or drop them: a ring drilled
  clear of its seams came back with a volume of -834.02 for 809.27. With `CheckResult` off nothing said so. The seams are
  now kept, or made again where the merged face needs them.
- **Fixed: a simplified solid is always compared with the one it was made from** (decision 86904), by the area its changed
  faces cover of each surface, then by volume.
- **Fixed: faces that can't be merged rightly are left unmerged, and the rest is merged** (decision 86907), such as three
  quarters of a ring joined across its seam. That was a success with faces that didn't close, or an invalid solid of the
  right volume. `Simplify` warns with `healing.simplify-failed`, a Boolean with `boolean.not-simplified`. Only where that
  doesn't mend it does `Simplify` fail, or a Boolean return its result unsimplified.
