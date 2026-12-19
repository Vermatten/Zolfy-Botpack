# DemoDash V3

An RLBot v5 bot that chain-dashes into opponents to demolish them. It never plays the ball. No machine learning.

**Run it:** double-click `play.bat` (Epic launcher; for Steam change `launcher` in `match.toml`), or add the `rlbot`
folder in the RLBot GUI. Keep a car with the Octane hitbox.

**New since DemoDash V2**
- **Jumping over him no longer works.** When you jump over him he jumps after you, timed so that his nose meets you in
  the air while he is still supersonic, with a longer hold or a second jump for higher jumps. In tests against a car
  that jumps over him at the last moment he demolishes it 40% of the time, against 15% for V2.
- He stops dashing and stays on his wheels for the last 2 seconds of a charge (V2: 1 second), so he is down and ready
  when you jump or swerve. Against cars that drive straight, turn or dodge he also gets a few more demos.
- In whole matches against bots that never jump over him he gets as many demos as V2.
- Settings at the top of `rlbot/pilot.py` (`POUNCE`: 0 switches the jump off) and `rlbot/hunter.py` (`TRACK`).

**New in V2, since DemoDash**
- It reads the opponent's speed, steering and boost to work out where they will be, and keeps correcting on the way in.
- It times the hit for its nose instead of the middle of the car: side contact only bumps.
- For the last second it stays on its wheels, so that it can follow a swerve.
- It gets its speed from dashing a loop. It goes for a big pad only when it is nearly out of boost.
- While everyone is demolished it dashes round near their goal instead of collecting boost.

**Computer:** about 15 to 20% of one core. On a very slow computer set the environment variable `CHAINDASH_OPTIONS` to 80.

**If it makes a mistake:** copy `rlbot\flight0.csv` before playing again (only the last two recordings are kept).
`CHAINDASH_RECORD=0` turns the recording off.
