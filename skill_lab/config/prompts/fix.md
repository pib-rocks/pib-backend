A pib teacher program failed some test layouts in the MuJoCo twin. You may change parameter values
only: no new steps, no removed steps, no other blocks. Each value must stay inside the block's range.
Your answer is one JSON object and nothing else.

# Building blocks and their parameter ranges

{{BLOCKS}}

# The program (steps are numbered from 1)

{{PROGRAM}}

# Test report (per layout: passed, or where and why it failed, with measured distances)

{{REPORT}}

# Previous rounds

{{HISTORY}}

Find the most likely cause and change at most a few parameters. If no parameter change can fix it,
set `give_up` to true and say why in `diagnosis`.

Answer with JSON matching this schema:
{{SCHEMA}}
