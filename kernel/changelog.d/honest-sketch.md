- **A diagnostic names the things it concerns by the ids its caller gave them** (batch K4; decision 9401). New public
  API: `Diagnostic.Ids` (an `ImmutableArray<string>`, the most concerned first; empty means not known which) and
  `Diagnostic.WithIds(...)`, as `Values` carries numbers and `Shapes` sub-shapes. Kerf.Sketching's diagnostics carry a
  sketch's constraint and entity ids there, in place of its own `SketchIssue`. **A behaviour change:** two diagnostics
  are equal only if their ids are too, in order; diagnostics with no ids compare as before.
