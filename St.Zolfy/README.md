# DashSave V3.1

An RLBot v5 goalkeeper that gets around by chain dashing. Hard-coded: no machine learning.

**Run it:** double-click `play.bat` (Epic launcher; for Steam change `launcher` in `match.toml`), or add the
`rlbot` folder in the RLBot GUI. It works alone and next to team-mates in 2v2 and 3v3. Keep a car with the Octane hitbox.

**Update of 18 December (same name, same folder)**
- **Kickoff:** faster speedflips (about 0.15 s sooner at the ball) that burn boost all the way in, and when the opponent
  gets there first it flips into the ball instead of being used as a ramp. In tests it reaches the ball first far more often.
- **Boost:** it only fetches boost when nothing can happen for a while and the ball is not coming into its half.
- **Dashing on the spot:** it read the game's dodge timer one tick wrong, so it spoiled good setups in mid-air. Fixed:
  most setups now turn straight into a run of dashes.
- **Ready when you dribble at him:** while an opponent has the ball close in his half he stops dashing on the spot
  and waits on his wheels, ready for the shot (`DRIBBLE = 0` in brain.py switches this off).
- **Stuck in a wheelie:** after dashing on the spot he could sit nose-up on his back wheels for a second while a shot
  came; now he drives straight out of it. His jump of last resort no longer brakes him when he is rolling backwards.
- **Lighter:** it no longer repeats work it has already done; it plays exactly the same.
- In tests on 252 matches it concedes about 0.71 goals a minute, against 0.94 for the first V3.1.

**New since DashSave V3**
- **Dashing on the spot:** V3 could park slightly crooked and then just stand there; that is fixed. It starts with the ball a bit closer, keeps
  going longer, and copes when the game skips ticks (60 frames a second instead of 120).
- **High shots:** it no longer waits under an opponent's high ball that is already flying in, but goes for it.
- **Balls on the goal line:** it keeps going for the ball until all of it is over the line.
- **Boost:** with less than 25 it takes more risk to fetch a big pad, and with less than 45 it takes the small pads near the goal.
- **Kickoff:** without an attacker in the team it speedflips at the ball, dashes on and hits it.

**New in V3, since V2**
- **Going home:** it dashes most of the way instead of driving, and its first dash no longer rolls it onto its side. When a
  shot can come soon it turns on its wheels first and stays down.
- **In the goal:** alone, it waits in the middle, a little towards the side the ball is on, and dashes forwards and backwards
  on the spot. When a shot is possible it stops and stands on its wheels.
- **Challenges:** it goes for the ball, and breaks off, when St. Peter would. When an opponent has the ball high, on a wall or
  in the air, it does not run underneath: it stays between the ball and the goal.
- **Caught out of place:** with a shot coming it first gets into the line of the shot.
- **After losing control** it is back to dashing sooner.

**How it plays**
- **Saves:** when the ball is heading for the goal, or is loose close to it, it goes for the ball, in the air too, and
  clears it to the side.
- **It does not attack**, apart from the kickoff; with an attacker in the team it stays home there too. With less than 40 boost and no danger it fetches the big pad in the corner.
- **Several DashSaves** share the goal: one at each post, a third in front.

On its own it will not score, so in 1v1 it can only hold out. It is meant as the goalkeeper next to an attacking bot.

**Settings** at the top of `rlbot/brain.py`: `MIDDLE` (1: waits in the middle, 0: at a post as in V2), `PETER_TIMING` and `OVERHEAD`
(0 switches St. Peter's timing and the rule for high balls off), `KICK` (0: stays home at kickoff), `CALM` and
`CALM_NEAR` (higher: stops dashing on the spot sooner), `LOW_BOOST`, `EMPTY` and `TOP_UP` (when it fetches boost).

**Computer:** one bot needs about 10-15% of one core of a fast processor. On a very slow computer set the environment
variable `CHAINDASH_OPTIONS` to 80 (normally 130).

**If it makes a mistake:** every tick, with the ball, is recorded in `flight0.csv` (and `flight0.old.csv`) next to `bot.py`.
Copy them before playing again, because only the last two are kept. `CHAINDASH_RECORD=0` turns the recording off.

Files: `brain.py` decisions, `pilot.py` movement, `dance.py` dashing on the spot, `speedflip.py` the start of the kickoff, `surface.py` walls, `bot.py` the RLBot side,
`planner.py` and `chaindash_planner.dll` the search (Rust), `dashes.bin` dash plans to start from.

Credit: when to challenge comes from St. Peter, the goalkeeper of the Kamael family by Impossibum (RLBotPack).
