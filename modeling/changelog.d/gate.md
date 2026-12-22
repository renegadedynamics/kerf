### Added: the assurance coverage ledger (lane GATE; tests only)

- **Every public member of Kerf.Modeling that makes an object, and every public constructor of one, is called and its
  result's `Assurance` read** (decision 99302, `AssuranceCoverageTests`, on the sweep `WarningsReachObjectsTests` uses).
  A result reading `ShapeAssurance.Unstated` (nothing stated) or a step that "states no figures" must be listed in
  `tests/Kerf.Modeling.Tests/Reference/Assurance/assurance-missing.tsv`, which only shrinks: the work list of the figures
  still to state.
