# Installation (Linux-first)

This project is an **engineering build** of a non-certified A320 simulator.
It provides a headless CLI runner, a real wgpu/winit 3D window, a clickable
menu, cockpit displays, and audio through cpal when the optional features are
enabled. The default build still needs no external crates; `gpu` and `audio`
are opt-in features.

The GUI on Linux needs a working display and a Vulkan (or other wgpu) adapter.
On hosts that expose both Wayland and X11, the renderer prefers X11 so a driver
that only implements `VK_KHR_xcb_surface` can still present. Headless CI skips
the display-only window gates rather than faking them.

## Prerequisites (Debian/Ubuntu example)

| Requirement | Minimum | Notes |
|---|---|---|
| Rust toolchain | stable, Cargo **1.83+** | Workspace uses edition 2021 and `Cargo.lock` v4. Older Cargo cannot read the lockfile. |
| CMake | 3.20+ | Invoked by `rust/ffi/build.rs` to build the C++ library. |
| C++17 compiler | GCC 9+ / Clang 10+ | `g++` or `clang++` with C++17 support. |
| Build tool | Make or Ninja | Whatever CMake selects as generator. |
| Bash + coreutils | any recent | Required by `scripts/*.sh` (`sha256sum` for release checksums). |
| GPU stack (optional) | Vulkan or equivalent | Only for `--features gpu -- gui`; headless builds and tests do not need it. |
| Audio stack (optional) | ALSA/PulseAudio + cpal | Only for `--features audio`; the default mixer records events without a device. |

Install with, for example:

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake pkg-config git coreutils
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
```

macOS and Windows are not the primary targets. On macOS, install CMake and a
C++17 toolchain with Homebrew; the C ABI is built with CMake, so the same
commands usually work. On Windows, use WSL2 or MSVC with a CMake-compatible
generator; path handling in `scripts/package.sh` assumes a POSIX shell.

## Build from source

From the repository root:

```bash
cd a320-flight-simulator
./scripts/build.sh          # equivalent to: cargo build --workspace
```

If the helper scripts are not executable:

```bash
chmod +x scripts/*.sh
```

Cargo builds `rust/ffi`, whose `build.rs` configures and compiles `cpp/` with
CMake into a static library, then links it into the Rust crates. No separate
C++ install step is needed. The first build is slower because C++ is compiled;
subsequent builds are incremental.

## Verify the build

```bash
./scripts/test.sh           # cargo test --workspace + CTest for native C++ tests
cargo test -p ui            # UI state-machine, validation, JSON and menu tests
cargo run -p a320-sim -- info
cargo run -p a320-sim --features gpu -- gui   # interactive window (needs a display)
```

`a320-sim info` prints the C++ ABI version, implementation string and physics
timestep. It does not open a window.

## Run a headless flight

```bash
cargo run -p a320-sim -- run --scenario parked  --seconds 10
cargo run -p a320-sim -- run --scenario start   --seconds 12
cargo run -p a320-sim -- run --scenario takeoff --seconds 70
cargo run -p a320-sim -- run --scenario cruise  --seconds 60 --verbose
```

Scenarios are deterministic demonstration runs of the C++ 6-DOF model; the
control law in `rust/app` is a demonstrator, **not** the aircraft autopilot.
Use `cargo run -p a320-sim -- help` for the full command list.

## Create a reproducible release directory

```bash
./scripts/package.sh
# or: ./scripts/package.sh /path/to/output-dir
```

The script uses `cargo build --release --locked --workspace`, then assembles a
versioned and target-tagged directory under `release/` containing the release
binary, `data/`, `assets/`, `docs/`, `README.md`, `LICENSE` and a `SHA256SUMS`
manifest whose paths are relative to the release root. Verify it with:

```bash
cd release/a320-simulator-<version>-<target>
sha256sum -c SHA256SUMS
```

The checksum manifest lists every packaged file except itself. It is generated
from a sorted file list, so identical inputs produce identical output; binaries
themselves are only as reproducible as the toolchain used to compile them.

## Where the UI and renderer fit

`rust/ui` provides the screen state machine, validated flight-setup and
settings models, and the menu renderer. The real GUI consumes that state:
clicks are normalised and routed through `AppFlow`, physics starts only after
a validated setup, and the renderer draws 3D scene parts plus cockpit screens.
`rust/rendering` owns the wgpu backend (software fallback included) and
`rust/cockpit` owns the PFD/ND/ECAM data and raster textures. See
`rust/ui/README.md`, `rust/rendering/src/scene/README.md` and
`docs/USER_GUIDE.md`.

## Safety notice

This is non-certified software simulation. It is not an aircraft, flight
control system, or a substitute for qualified aviation training.
