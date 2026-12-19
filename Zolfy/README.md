# DashStriker V3.5 old (the 17:10 version of 2026-12-18, kept for comparison)

An RLBot v5 player that gets around by chain dashing. Hard-coded: no machine learning.

**Run it:** double-click `play.bat` (Epic launcher; for Steam change `launcher` in `match.toml`), or add the
`rlbot` folder in the RLBot GUI. It works in 1v1, 2v2 and 3v3. Keep a car with the Octane hitbox.

**New since V3**
- **Fewer free goals:** he no longer runs up for a dropping ball that the opponent can reach first. That was the
  biggest cause of goals against right after he gave up a play. He also burns boost to get home and to saves.
- **Kickoff:** boost all the way in, and when the opponent is there first he flips into the ball instead of giving
  it away. Against V3 he wins 99 of 169 kickoffs (V3 against itself: 78 of 173).
- **Dashes:** the first dash of a chain lands flatter, he drives out of wheelies, and he reads the game's dodge timer
  correctly, so fewer dashes fail.
- **Tested in the simulator against V3:** 1v1 +0.35 goals a match (40 matches); 2v2 24 wins, 8 draws, 8 losses
  (40 matches); 3v3 about level. Against Necto he still loses clearly (1v1 about 12% wins, 2v2 and 3v3 none).

**New in V3, since V2**
- Kickoff: a speedflip that lands on four wheels, then dashes to the ball. Boost is used for the flip only.
- Attack: it dashes until much closer to the ball, starts new chains sooner, and dashes for a run-up (or a boost pad)
  instead of waiting under a high ball.
- 2v2: on kickoff the team-mate cheats up behind the taker, and the two swap roles less.

**Update, 16 December 22:00**
- Kickoff: a more solid hit, and from the spots just off the middle it is aimed past the opponent.
- No aerials in attack for balls that would be met low.
- After an awkward touch it turns upright properly, also from lying on its roof in the air.
- With time and no opponent near, it takes a controlled touch ahead of itself instead of shooting from far out.
- 3v3: in attack, the second car goes for a demo on the defender closest to the ball.
- 2v2 and 3v3: no more dashing off for a run-up, which left the team-mate alone.

**Update, 17 December**
- Getting to the ball: it used to find no touch at all when it had to turn round or brake first. Now it does, and it can
  use the handbrake or reverse into the ball. This helps in saves as well as in attack.
- Dashes that would tip the car over are left out.
- 2v2 and 3v3: two team-mates stuck against each other back off, and a boost pad is left to a team-mate who is closer and needs it.
- It needs less memory: all the bots on a computer share the stored dash plans.

**How it plays**
- **Moving:** chain dashes on the floor, wall dashes on the walls. Boost is for kickoffs, touches, aerials and landings.
- **Hitting the ball:** for the last second before a touch it stops rushing. It tries about 100 ways of steering,
  braking, jumping, dodging or flying into the ball in a physics simulation and plays the one that sends the ball best.
- **Team:** the car that gets there first attacks, the next supports, the last guards. When the goal is guarded and a
  team-mate can reach a good spot in front of it, it passes.
- **Defending:** when the ball is heading into its own goal, any touch that stops it will do.

**Computer:** one bot needs about 15 to 20% of one core of a fast processor, and a whole 3v3 of them about one core.
On a very slow computer set the environment variable `CHAINDASH_OPTIONS` to 80 (normally 130).

**If it makes a mistake:** every tick, with the ball, is recorded in `flight0.csv` (and `flight0.old.csv`) next to `bot.py`.
Copy them before playing again, because only the last two are kept. `CHAINDASH_RECORD=0` turns the recording off.

Files: `brain.py` decisions, `pilot.py` movement, `surface.py` walls, `bot.py` the RLBot side, `planner.py` and
`chaindash_planner.dll` the search (Rust), `dashes.bin` dash plans to start from.

**Dash combo counter:** with rendering on in RLBot, the top left of the screen shows how many dashes are in his
current combo (a dash within 1 s of the last one carries it on) and his best combo (PB). The PB is kept in
`rlbot/dash_pb.txt`; delete that file to reset it.
