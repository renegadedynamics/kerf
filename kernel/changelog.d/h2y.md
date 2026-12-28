### Fixed: hollows refused that can be made, and rooms lost with nothing said (lane H2Y)

- **More hollows with openings are made** (decision 89302): open at a step's riser, at a wall of a pocket, at the side of a rib, round a pocket or bosses, at two sides that meet. They were refused.
- **Solids whose faces are rational splines, as in many STEP files, are offset and hollowed** (decision 89301). A face with doubled knots was refused as creased, though it runs on smoothly.
- **Results change: hollows with a room filled in are refused** (decision 89303), and the error says where the room was: rooms up to about 1.2 walls deep where plates cross or about a hole through a rod.
