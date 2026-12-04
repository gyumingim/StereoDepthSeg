#!/usr/bin/env python3
"""Record the user's manual layout correction (2026-12-04, top-down screenshot of room1.html, ceiling off) as layout_hint_user.json.
User: the closure wall along the left side of the long (right) part, from the orange cabinet down to the small (lower-left) part, is NOT a
wall - that side is open. The real outer wall: from the long part's top-left corner (at the orange cabinet) straight along the long part's
top-wall line until above the small part's outer wall, then straight down to the small part's top edge.
In room axes (a1, a2 of surfaces_closed.json, metres on the floor plane): long-part top wall = merged line x = 7.461 (surface 12),
long-part left edge y = -3.0, small-part outer edge y = 1.0, small-part top edge x = 3.0. footprint_new = old U rect[x 3.0..7.461, y -3.0..1.0].
  py.sh r1_make_hint.py"""
import json, time
import numpy as np
from r1_common import OUT, jdump

L = json.loads((OUT / "surfaces_closed.json").read_text()); fr = L["frame"]
p0, a1, a2 = (np.array(fr[k]) for k in ("p0", "a1", "a2"))
W = lambda x, y: (p0 + x * a1 + y * a2).round(4).tolist()
A, B, C = (7.461, -3.0), (7.461, 1.0), (3.0, 1.0)
hint = dict(made=time.strftime("%F %T"), by="user (via main session), top-down screenshot of room1.html", kind="union_rect_with_new_walls",
            frame=fr, rect_room_axes=dict(x=[3.0, 7.461], y=[-3.0, 1.0]),
            new_walls=[dict(name="outer wall along long-part top-wall line", room_axes=[A, B], world_floor_endpoints=[W(*A), W(*B)]),
                       dict(name="outer wall down to small-part top", room_axes=[B, C], world_floor_endpoints=[W(*B), W(*C)])],
            removed_note="closure walls of v1 that end up inside the new footprint (computed by r1_layout.py, listed in surfaces_closed_v2.json)",
            texture="new walls forced never-seen (purple): no photo shows them as walls",
            fill_enclosed_holes=True)
jdump(hint, OUT / "layout_hint_user.json"); print(json.dumps(hint["new_walls"]))
