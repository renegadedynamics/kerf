### Fixed: hollows refused that can be made, and rooms lost with nothing said (lane H2Y)

- **`Hollow` makes more parts with openings** (kernel decisions 89301 and 89302): open at a step's riser, at a wall of a pocket, at the side of a rib, round a pocket or bosses, at two sides that meet, and parts read from STEP whose faces are rational splines. They were refused.
- **Results change: a hollow with one of its rooms filled in is refused** (kernel decision 89303), and the error says where.
- **A hollow whose openings leave its wall in pieces is made** (kernel decision 89304), as a block open round its pocket: the pocket's lining is a solid of its own. It was refused.
- **A mitred hollow of a part with a low step is made** (kernel decision 89304): a step of up to a tenth of the wall was refused as too thick there.
