"""
Claude-based pick/place planner.

Will take a list of cup positions (in robot base-frame coordinates,
already mapped by calibration/) and a natural-language goal (e.g.
"stack all cups into a single tower"), and return an ordered sequence
of pick/place actions for action/ to execute. Responsibilities to
implement:

- build an Anthropic client (anthropic.Anthropic()) using
  ANTHROPIC_API_KEY from the environment
- construct a prompt describing the cups (color, position) and the
  goal, asking Claude (config.CLAUDE_MODEL) for a structured plan
- parse the response into a list of steps, e.g.
  [{"action": "pick", "cup": "red", "at": (x, y, z)},
   {"action": "place", "cup": "red", "at": (x, y, z)}, ...]
- validate the plan (every pick has a matching place, coordinates are
  sane) before handing it to action/
"""
