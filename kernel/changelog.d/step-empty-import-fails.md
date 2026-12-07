- **Breaking: a STEP read that gives nothing fails, saying why** (decision 13501; the owner's ruling of 7 December 2026,
  amending decisions 2308 and 2315). `Step.Read` and `Step.ReadAsync` of data that parses but gives no shape (no face,
  edge or vertex in the model) fail with `exchange.nothing-done`, now also `Step.NothingDone`, where a model of empty
  parts was a success: an empty success looked like a valid model of nothing. The message says why: the data holds no
  product or shape representation to read (how many of its entities are of types the reader doesn't support, naming
  them), every entity is of such a type, or its roots for transfer, how many and of which STEP types, gave no shape, and
  how many failed, with the first failure's text; the values `entities` and `roots`. The read's warnings come with the
  error (`exchange.entity-skipped` naming what was left out). A read that gives some shapes and leaves others out is a
  success with its warnings, as before. A model of tessellated faces, which have no vertices, is no longer called empty
  in `exchange.entity-skipped`'s message. **What a caller does:** treat the failure as it treats any failed read; a
  caller that tested a model for emptiness after a successful read can drop the test.
