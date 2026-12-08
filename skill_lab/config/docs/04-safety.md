# Safety

- **Claude never writes code that runs.** Its three jobs return JSON that is checked against a schema; the teacher program is checked block by block by the interpreter.
- **The key stays in the service.** It is read from Cerebra's key store (System › Keys) for each call and never reaches the browser.
- **Nothing trains or moves until you press the button.** Training starts only from "Start training"; the robot moves only from "Run on pib".
- **Dry run first.** Without motors (VirtualBox) or on an unverified joint mapping, "Run on pib" computes the joint trajectories and shows them without sending them.
- **Robot runs pause training,** so the runner gets the CPU at 50 Hz.
- **First real runs must be supervised,** slow, with an e-stop at hand.
