### Fixed: STEP

- **A solid with a closed rational B-spline face whose end weights differ** (a loft joined round its loop, a
  reparametrised sphere) exported to STEP and imported again was another solid, or an open shell, silently (kernel
  decisions 95701, 95702, 96801): 6583.89 for 6470.58. It is now read as written, and Booleans and `Clean` across such a
  face's seam give the right face (96501).
- **A STEP solid that reads back open** (its shell isn't closed in the file) comes with the kernel's warning
  `exchange.solid-not-closed` (decision 96802), where the import said nothing.
