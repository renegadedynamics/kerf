- **Fixed: OCCT's CHE900 part is hollowed wherever it is and whatever its size** (the kernel's decision 99601): with
  `Hollow`, `Shell` or `Offset` with openings and round joins it built at its own place and was refused moved by 0.1 mm
  at a hundred times the size. Shown for that part at thirty sizes and places; other parts with round joins weren't run
  at other places.
- **Changed: the scaled retry of a failed shell or offset runs at every size** (the kernel's decision 99602;
  `offset.scaled`): the copy is 400 to 800 across (it was 100 to 200, for parts under 10 only), a large part scaled down
  as a small one is scaled up. Exponents reported for small parts are two more than before.
