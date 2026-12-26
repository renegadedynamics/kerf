### Fixed: a Boolean with a ball whose pole comes near a side could run for days (lane HNG)

- **Fixed: a cut or common with a sphere whose pole comes near the other shape's surface could run for days, and no
  time limit stopped it** (issue 247; decisions 86701 and 86702). An end of the section beside the pole was moved 1e13
  round it, and the face built there was searched one turn at a time. A face whose curves run over more than a million
  periods of its surface is now refused, with a message that says so, as is a section moved more than four turns round
  one (issue 241).
- **Results change: some Booleans of solids that were refused are made.** Where every other way of making a Boolean again
  fails, it is made once more with its spheres turned if a pole comes within a hundredth of the radius of the other
  inputs, and kept only if points about each crossing show it is right (`boolean.retried-with-spheres-turned`; decision
  86703). Of 24,000 random Booleans with small tools at seams and poles, 133 of 508 refused before are now made. Sheets,
  wires and solids of one side that may overlap are refused as before.
- **A Boolean made after such a refusal is proved right at points or refused** (`kerf.invalid-result`; decision 86705), so
  one that ran for days doesn't come out valid and wrong. `RetryWithSpheresTurned` can give an invalid result for it.
- **A time limit or cancel stops a Boolean sooner** (`Cancellation.Within`, `Use`; decision 86704). The token is now also
  looked at between a Boolean's parallel jobs and inside its curve fitting, where 1.2 s could pass without a look.
