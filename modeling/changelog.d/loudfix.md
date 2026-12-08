- **`Operations.Split` by a face or shell refuses `Keep.Inside` and `Keep.Outside`** (the kernel's decision 50003) with
  `ArgumentException`, as a plane does: they returned every piece, as `Keep.All` would. Both forms now say "Inside is
  invalid: a split keeps Top, Bottom, Both or All."
- **`Keep.All` with a face or shell fails `kerf.invalid-result` where a piece isn't valid or the pieces don't sum to the
  solid** (decision 50003), where it returned them silently: a loft at a scale of 1000 split by a crossing sphere.
- **`Operations.Split` by a curved face or shell with `Keep.All` returns the pieces where their sides can't be told**
  (decision 50003): a closed splitter (a sphere's face inside a box) or one touching the solid tangentially (a sphere
  inscribed in a cylinder; Swarf's Up to a face, a prism of radius 10 against a sphere's face of radius 10) failed
  `modeling.not-split` for every keep, though the pieces were right. `Keep.All` needs no sides; its pieces are checked
  valid and summing to the solid's volume (`kerf.invalid-result` if not). `Keep.Top`, `Bottom` and `Both` still fail there,
  now saying the sides can't be told and that `Keep.All` returns the pieces. The docs say "Top" is the side a curved
  face's normal points to.
- **Fillets and chamfers** take the kernel's check by volume and its right fillets at seams (decisions 50001 and 50002).
