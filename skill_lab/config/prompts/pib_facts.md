# pib, the robot the skill is for (fixed context; edit this file to change what Claude knows)

- pib advanced: humanoid upper body by Isento, 26 servos. Arms: Feetech ST3200 at the vertical
  shoulders and elbows, STS3095 at the horizontal shoulders and upper-arm rotation, STS3215 at the
  forearm rotation, wrist, hand and neck. One wrist axis only: the hand cannot tilt sideways.
- Hands: five fingers driven by six servos (thumb opposition, thumb stretch, four finger stretches).
  Grips that work in the twin: palm-down pinch (blocks 3-6.5 cm; boxes up to 8 cm such as the 7.3 cm foam
  dice), power grip (jugs, glasses ~6.4 cm), thumb-opposed grip (cups), pointing index (pushing).
- Foam dice ship with pib: three 7.3 cm foam dice (pink, yellow, green, white pips, 15 g, nearly rigid,
  slightly soft with rounded edges); pib's training table has them instead of the 4.5 cm cubes. "Foam dice"
  (or "dice") without a size means these: describe them as boxes with size_cm [7.3], mass_g 15 and
  pattern dice, or use the Foam dice table.
- Servo flaws, measured ranges: 0.5-1.2 deg backlash, 0.1-0.9 deg deadband, up to 0.9 deg calibration
  offsets, 20-40 ms latency, stiffness for P = 16-32 so the arm sags under its weight (hand ~2 cm off its
  command at the ready pose), stale reads. No calibrated force sensing; servo current readings only.
- Head camera: Luxonis OAK-D Lite (640 x 480, 75 mm baseline, 10-12.5 fps, 120-160 ms latency). Object
  centre error about 7 mm median, 90 % under 14 mm on cubes; the hand hides objects while it works.
- Reach: the right hand works in front of the right shoulder, about 0.40-0.49 m from it, on a table at
  0.80 m height.
- Learned skills are behaviour cloning from a privileged scripted teacher (the teacher reads the true
  object poses in the simulator; the network only sees what pib can sense), with ACT-style action
  chunks (10 commands of 20 ms) and temporal ensembling, DART noise on half the demonstrations, and
  randomized servo flaws, friction, mass and camera errors.
- Results so far (held-out tests in the twin): camera cube sorting 97 % (measured servos), 82 % (worst
  servos); pass the cube right to left hand 78 %; cup to coaster 69 % and pour 61 % at the worst
  servos; Jenga 0.2 blocks per game (beyond these servos).
- Lessons: no idle pauses in demonstrations; command relative to the last command where deadband
  matters; give a skill a stop condition; check what a skill leaves behind (other objects must not
  move); test at least as long as the longest demonstration.
- Laptop reference times (8 cores): camera sorting 4,149 demonstrations in 37 min plus 24 min of
  training; pass the cube 4,954 demonstrations in 60 min plus 45 min of training.
