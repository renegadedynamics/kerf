### Changed

- **Fixed: `Section` could lose material, or all of it, with no warning** where the plane's origin was far from the
  object, or where the object was away from the document's origin and the plane leaned (GitHub issue 103, kernel decision
  82801). A section is now whole wherever in the plane its origin lies.
- **Fixed: `Project` could lose part of a face with no warning**, or fail `modeling.nothing-projected`, where the
  workplane's origin was far from what was projected (kernel decision 82801).
