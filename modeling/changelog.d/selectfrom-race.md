- **`Faces(Select.Last)` and the other `Select.Last` and `Select.New` selections, asked of one object from several threads
  at once, no longer throw a `NullReferenceException` now and then** (Swarf's report of 4 December 2026; decision 32801).
  A record worked out what it needed when first asked and kept it in a way another thread could read half written. Now
  each thread gets the answer it would get alone. Nothing else changes.
