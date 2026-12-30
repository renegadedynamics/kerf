### Fixed: a round lost on a part placed far from the origin (lane FAR-HUB)

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (new since 0.13.1, which refused these; decision 95851). They are now built, and a fillet's or a chamfer's result that still has an edge asked for,
  as sharp as it was and all along, is refused.
- **Fillets that were refused only because the part is far from the origin now build** (decision 95852): one that fails further than 64 times the
  part's size away is tried once more near the origin. Such a failure takes two to four times as long.
- **Fixed: a fillet or a Boolean could run for minutes or longer where two curved edges lie side by side just past the tolerance**, about 3e-7 apart, and
  couldn't be cancelled (decision 95853), as where a round leaves 3e-7 of a tube's wall. 0.13.1 did too.
- **Fixed: a fillet or a Boolean of two faces that all but lie on one another could take most of a minute to hear a cancellation** (decision 95855).
- **A chamfer's work limit now stops a long search for where two edges meet** (decision 95857), so that some chamfers that took minutes to be refused stop with
  `fillet.work-limit-reached`. What was built is the same.
