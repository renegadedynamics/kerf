- **Fixed: a `Hollow`, `Shell` or `Offset` with openings no longer builds or fails by where the part is** (the kernel's
  decision 99601): OCCT's CHE900 part hollowed by 5 mm built at its own place and was refused moved by 0.1 mm at a hundred
  times the size.
- **Changed: the scaled retry of a failed shell or offset runs at every size** (the kernel's decision 99602;
  `offset.scaled`): the copy is 400 to 800 across (it was 100 to 200, for parts under 10 only), a large part scaled down
  as a small one is scaled up. Exponents reported for small parts are two more than before.
