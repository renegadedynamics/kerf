### Fixed: rounds that overlap a neighbouring round (lane FOF)

- **Changed: two feet, or two holes' mouths, whose fillets overlap are now always the two joined**, whichever is made first and in one call or two
  (decision 87101, which corrects 86603). With the larger first, the smaller's ball could be rolled on up the larger's round instead, and as a gap grew the
  part went from one to the other, by up to 0.16 in volume on bosses of radius 6 and 3. Bosses with bores in them are the same.
- **Fixed: a fillet beside another round it overlaps could keep both whole where they cross** (decision 87102): valid, nothing said, and
  what the two share in the volume twice, up to 0.13 of 46,713. Such a call now gives the right part or fails.
- **Where the two can't be joined the call fails** with `fillet.reaches-feature`, or `fillet.failed` for one call, saying that they overlap. Those are
  mostly rounds that only just do: a radius a tenth larger often joins, and one a tenth smaller is often clear.
- **Feet that overlap are built in one call** (decision 87104): round, square or slots. They failed with `fillet.failed`.
- **Upgrade note:** some calls that gave a part now fail, or give the two joined where they gave the ball. In 12,994 tried, 371 that now
  fail had the overlap twice, 313 were the ball with no join to be had, and 86 only just overlapped, 85 of them the ball by less than 1.2e-4 in height.
- **As before:** beside a wall's round, a bend, or a boss that hangs over the plate's edge, a smaller fillet made second still rolls on up it.
- **Known miss:** `Fuse` called on its own on two such feet can count the overlap twice, with no warning.
