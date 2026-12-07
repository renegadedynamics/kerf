- **Breaking: `Importers.ImportStep` and `ImportStepAsync` fail where nothing is read** (the kernel's decision 13501;
  the owner's ruling of 7 December 2026). STEP data that parses but gives no shape (no product or shape representation,
  every entity of a type Kerf doesn't support, or every part lost to entities that couldn't be read) fails with
  `exchange.nothing-done` (the kernel's `Step.NothingDone`), "Could not import <name>: Nothing was read: " and why, with
  the reader's warnings beside it, where it was an empty `Assembly`, a success. An import that gives some shapes and
  leaves others out still succeeds with `exchange.entity-skipped`.
