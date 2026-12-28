### Fixed: hollows that were still wrong with nothing said (lane HJN)

- **`Hollow` keeps every room** (kernel decision 87903): where a neck thinner than two walls, or a dip, parts the room in two,
  one was filled in. Two boxes joined by a bar, hollowed by 2.5, gave 12945 for 9570.
- **Overlapping bosses, rods with a flat, and flat-sided parts open at a side are hollowed right** with the intersection join
  (kernel decisions 87901, 87902 and 87904; GitHub issue 180).
- **Results change: some hollows that came out wrong are refused** (kernel decisions 87904 to 87908), and the error says where.
- **A hollow or offset whose repair is found wrong says how** (kernel decision 87904), not only that what was made isn't valid.
- **`Hollow` refuses a closed wall that came out inside out**, with a negative volume or more than the solid's (kernel decision 87909).
