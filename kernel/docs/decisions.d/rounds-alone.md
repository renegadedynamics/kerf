## Rounds put back beside a moved face (placeholder 95601)

95601. **A face moved beside rounds is refused where the rounds put back would round edges that weren't rounded** (`OffsetOperations`, faces). The
rounds beside a moved face are taken off, the face is moved, and they are put back; the fillet carries a round over every edge that runs on
smoothly from its own, and where the rounds left on beside it end at a sharp edge, that edge is one. A 0.14.0 fault: 0.13.1 refused these.
**Now** a face of the result that comes neither from the edges rounded again nor from the solid before them refuses the move. In 2,400 random
rounded parts 1,101 were right with and without it, 327 that were wrong are refused, and none that was right is.
