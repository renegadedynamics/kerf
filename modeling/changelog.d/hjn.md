### Fixed: hollows that were still wrong with nothing said (lane HJN)

- **`Hollow` keeps every room** (kernel decision 3900): where a neck thinner than two walls, or a dip, parts the room in two,
  one was filled in. Two boxes joined by a bar, hollowed by 2.5, gave 12945 for 9570.
- **Overlapping bosses, rods with a flat, and flat-sided parts open at a side are hollowed right** with the intersection join
  (kernel decisions 3898, 3899 and 3901; GitHub issue 180).
- **Results change: some hollows that came out wrong are refused** (kernel decisions 3901 to 3905), and the error says where.
- **A hollow or offset whose repair is found wrong says how** (kernel decision 3901), not only that what was made isn't valid.
- **`Hollow` refuses a closed wall that came out inside out**, with a negative volume or more than the solid's (kernel decision 3906).
