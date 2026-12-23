### Results change: closer fits

- **Rounds and sweeps are fitted more closely by default** (kernel decisions 93201, 93202; the rules are the tolerance
  policy's, above), so volumes, poles and pinned hashes of results with fitted rounds or sweeps move slightly. Each fitted
  face's tolerance now covers its distance from the true surface (a tube along a helix stated 1e-7 at 2.2e-5 off).
- **Fixed: a closed sweep whose path turns only slightly where it closes** (below the join tolerance, about 1e-4 rad) came
  back as made but invalid, its volume too large by the section's area times twice the corner extension. It is now right,
  and a sweep whose cleaning would make it invalid is kept as swept, with `modeling.not-cleaned`, never returned invalid.
- **Known limit:** a mitered sweep round a turn of about 1e-4 to 2e-4 rad whose section reaches 0.011 or less just past
  that turn is refused.
