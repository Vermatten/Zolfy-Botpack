# Zolfy bots (RLBot v5)

Three hard-coded RLBot v5 bots by Vermatten. None of them uses machine learning. They move by **chain dashing**: a series of flip-free dashes on the ground and on walls, planned by a search in a Rust planner.

| Bot | Agent ID | Role |
|---|---|---|
| Zolfy | `Vermatten/Zolfy/Normal` | Plays the ball: shots, aerials, rotation |
| St.Zolfy | `Vermatten/Zolfy/Goalie` | Goalkeeper: stays home, saves what comes |
| DemoDash-V3 | `Vermatten/Zolfy/Demo` | Chain-dashes into opponents to demolish them |

## Honest status

Zolfy is **worse than Necto**. It is not a strong bot, and it should not be treated as one. I started this method of making hard-coded bots chain dash, and the bots here are the first ones built with it.

## Running them

1. Build with [bob](https://github.com/RLBot/bob) (needs Docker running): `bob build bob.toml`, then `bob split bob_build`.
2. In the RLBot GUI, add the folder `bob_build_x86_64-windows` (Windows) or `bob_build_x86_64-linux` (Linux). That one folder adds all three bots.

Each bot needs a car with the Octane hitbox.

## Layout

- `bob.toml`: one `[[config]]` per bot. Each builds with `bot.Dockerfile` (or `prebuilt.Dockerfile` for DemoDash-V3).
- `Zolfy/`, `St.Zolfy/`, `DemoDash-V3/`: each bot's `rlbot/` folder. `bot.py` is the entry point, `bot.spec` the PyInstaller spec.
- `planners/dashstriker/`: Rust source for the planner used by Zolfy and St.Zolfy.
- `planners/demodash/`: Rust source for the planner used by DemoDash-V3 on Linux.
- `DemoDash-V3/rlbot/chaindash_planner.dll`: the Windows planner for DemoDash-V3, committed as built.

The planner library is built from source in Docker, except the DemoDash-V3 Windows DLL, which is committed as built.

## Credit

St.Zolfy's challenge timing comes from St. Peter, the goalkeeper of the Kamael family by Impossibum (RLBotPack). See `St.Zolfy/README.md`.

Planner source and build instructions: [planners/BUILD.md](planners/BUILD.md).
