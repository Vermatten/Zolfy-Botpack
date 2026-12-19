# Rendered by bob once per [[config]] in bob.toml.
# bot_dir = the bot folder in this repo, planner_dir = the Rust planner it uses.

# Stage 1: build the Rust planner for Linux and for Windows, from source.
FROM rust:1-slim AS planner
RUN apt-get update && apt-get install -y --no-install-recommends mingw-w64 && rm -rf /var/lib/apt/lists/*
RUN rustup target add x86_64-pc-windows-gnu
WORKDIR /planner
COPY {planner_dir}/ ./
RUN cargo build --release --locked
RUN cargo build --release --locked --target x86_64-pc-windows-gnu
RUN mkdir /out && cp target/release/libchaindash_planner.so /out/ && cp target/x86_64-pc-windows-gnu/release/chaindash_planner.dll /out/

# Stage 2: bob's own PyInstaller steps (same as bob's pyinstaller builder), plus the planner.
FROM ghcr.io/virxec/bob-base-images/python-cross:v1

COPY {bot_dir}/rlbot /usr/src/botsrc
COPY --from=planner /out/ /usr/src/botsrc/
WORKDIR "/usr/src/botsrc"

RUN mkdir _BOB_OUT

# Windows: PyInstaller under Wine
RUN WINEDEBUG=-all WINEPATH="Z:\\usr\\src\\win\\git\\cmd" wine ../win/uv.exe pip install -p ../win/python pyinstaller --requirement requirements.txt
RUN WINEDEBUG=-all WINEPATH="Z:\\usr\\src\\win\\git\\cmd" wine ../win/python/python.exe -m PyInstaller bot.spec
RUN mv ./dist ./_BOB_OUT/x86_64-pc-windows-msvc

# Linux: PyInstaller natively
RUN UV_PYTHON="/usr/src/linux/python" ../linux/uv pip install pyinstaller --requirement requirements.txt
RUN ../linux/python/bin/python -m PyInstaller bot.spec
RUN mv ./dist ./_BOB_OUT/x86_64-unknown-linux-gnu

CMD ["/bin/bash", "-c", "cd _BOB_OUT && bsdtar -cf - *"]
