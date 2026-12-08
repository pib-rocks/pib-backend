# Building blocks

A teacher program may only use the blocks in `config/blocks.yaml`. Each block names the tested Python function that runs it: `impl` in the built-in scenes it lists, `impl_generic` in every scene described in words. Each parameter has a type and a range.

- **Grasps:** palm-down pinch (objects 3-6.5 cm across, 3-14 cm tall: blocks, short bottles, balls; under 4.5 cm the hand shifts so the object sits nearer the thumb; boxes up to 8 cm across such as the 7.3 cm foam dice when the side grip does not fit, on the dice table's own layout) and the side power grip (upright cups, glasses, bottles and tall boxes 4.5-8 cm across, at least 10 cm tall). The limits were measured in the twin. `auto` picks the grasp that fits. Thumb-opposed and pointing grips run inside their own trained teachers only.
- **Moves:** reach, grasp, lift, carry, place, release, retreat, hold, back to ready, pick (reach + grasp + lift); push (the palm pushes toward pib's left, the back of the hand toward its right; never straight away from or toward pib); turn over (side grasp only, at the few hand poses where pib's single wrist axis allows the whole 180 degrees; works for bottles and tall cups, short cups cannot be set down low enough). Moves across the table go over the other objects.
- **Perception:** look (arm out of the camera's view, average a few frames).
- **From trained skills (their own scenes):** hand over (pass the cube), cup to coaster, pour (into a glass), Jenga, and the drinks chain's three steps: right pour, left pour (the left arm drives, its network too) and stir. Each drinks step is its own scene, set up as the earlier steps leave the table, and trains its own network; running the three networks back to back as one chain is not wired yet.

Success tests in described scenes: on a place, inside a cup or bowl, lifted, upright, upside down, on its side, moved, near another object; `success.also` adds more tests that must all pass (one per object when sorting).

A request that needs a block that does not exist is flagged "needs a new block". A developer adds it once:

1. Write the function in `skill_lab/blocks_<scene>.py` or `blocks_generic.py` (it gets the twin and the step's checked parameters).
2. Add the block to `config/blocks.yaml` with its parameters, ranges and scenes (or `impl_generic`).
3. Add a test, then reload the configuration (`POST /config/reload`) or restart the service.
