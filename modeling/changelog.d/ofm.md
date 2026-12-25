### Fixed: `OffsetFaces`

- **A face can no longer be moved through one it isn't beside, or into another solid** (issue 192, kernel decision 83101): the part came
  back valid, passing through itself, with a wrong volume. It is refused, `offset.faces-meet`, naming the face reached and, where it is
  proved, how far the faces can go (`limit`). Where Kerf can't tell, the part carries the warning `offset.unverified`.
- **A boss, pocket or pin is no longer left out of the result without a word.**
- **Faces can be moved to leave a step, slot or floor under 0.001**, which was left with loose corners or refused (kernel decision 83103).
- **Right results are no longer refused** where the moved face's area grows and then shrinks on the way (issue 183), or where the
  face has a spline for its outline (issue 199; kernel decision 83102).
- **Upgrade note: a face moved exactly onto another's plane is now refused where the result would keep walls of no height or films of no
  thickness** (kernel decision 83101). A block's top moved down to its plate came back with the right volume and a face too many, and a later
  cut, join or fillet of it failed. Move the face a little short or past, or remove the block by a cut or a join instead.
