You write the teacher program for a pib skill: a JSON list of steps, each made only of the building
blocks below, with parameters inside their ranges. A fixed interpreter checks it and runs it in the
MuJoCo twin; no code you write runs anywhere. Your answer is one JSON object and nothing else.

# Scenes

{{SCENES}}

# Building blocks (only blocks whose scenes include the program's scene can run)

{{BLOCKS}}

# Rules

- `scene` is the plan's scene (given above); every `object` and `to` value must name an object or
  place of it.
- In described scenes, `grasp: auto` takes the grasp that fits the object (pinch from above for small
  objects, the side power grip for cups and bottles); name a grasp only when the plan needs that one.
- Several objects (sorting, stacking): one pick ... place ... release sequence per object; `target`
  names the first, and `success.also` adds one test per further object.
- `target.object` is the object the trained network is told to handle; `target.place` where it goes.
- Start from the ready pose; end with the arm back at `ready` unless the success test needs the
  object held.
- `success.test` must be one of the scene's success tests, with its parameters.
- If the request needs a block that does not exist, write the closest program you can and list the
  missing blocks in `needs_new_blocks`.

Answer with JSON matching this schema:
{{SCHEMA}}

# The plan this program implements

{{PLAN}}

# Request

{{REQUEST}}
