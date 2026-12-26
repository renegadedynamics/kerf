### Fixed: a Boolean with a ball whose pole comes near a side could run for days (lane HNG)

- **Fixed: a cut or common with a sphere whose pole comes near the other shape's surface could run for days, and no
  time limit stopped it** (issue 247; decisions 86701 and 86702). An end of the section beside the pole was moved 1e13
  round it, and the face built there was searched one turn at a time. The end now goes where it was asked to. A face
  whose curves run over more than a million periods of its surface is refused, with a message that says so.
- **Results change: some Booleans that were refused are made.** Where every other way of making a Boolean again fails, it
  is made once more with its spheres turned if a pole comes within a hundredth of the radius of the other inputs, and
  kept only if 512 points say it is right (`boolean.retried-with-spheres-turned`; decision 86703). Of 24,000 random
  Booleans with small tools at seams and poles, 164 of 508 refused before are now made. Of those that gave a result before,
  one changed by more than rounding: a volume of 4,924.9 by 4e-5.
- **A time limit or cancel stops a Boolean sooner** (`Cancellation.Within`, `Use`; decision 86704). The token is now also
  looked at between a Boolean's parallel jobs and inside its curve fitting, where 1.2 s could pass without a look.
