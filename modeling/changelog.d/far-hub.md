### Fixed: a round lost on a part placed far from the origin (lane FAR-HUB)

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (kernel decision 95851). They are built now. New since 0.13.1, which refused these.
- **Fillets that failed only because the part is far from the origin now build** (kernel decision 95852), as at the feet of square bosses and round the
  mouths of pockets. A fillet that can't be built there takes two to four times as long to fail.
- **Fixed: a fillet or a Boolean could run for minutes or longer where two curved edges lie side by side just past the tolerance**, about 3e-7 apart, and
  couldn't be cancelled (kernel decision 95853), as where a round leaves 3e-7 of a tube's wall. 0.13.1 did too.
- **A 3D chamfer that can't be built near the origin, for a part placed far from it, is tried once more where the part is** (kernel decision 95856), as
  at the round end of a loft from a rectangle to a circle, some of which 0.13.1 made. Such a chamfer that can't be built in either place takes about twice as long to fail (up to 3.4
  times, measured with `ChamferMode.RollingBall`), and one made at the second try takes as long as the failed first one and more: seconds, or minutes for some lofts.
- **Some chamfers that took minutes to be refused now stop at their work limit** (kernel decision 95857), with `fillet.work-limit-reached` among the diagnostics: those where the
  fuse of the chamfer's faces meets two edges side by side at their tolerance, as at the round end of some lofts. `ChamferOptions.WorkLimitScale` raises the limit.
