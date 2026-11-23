# `cpp/atmosphere/tests` — D2 visual solar self-test

`atmosphere_visual_test.cpp` is a **standalone** self-test for the header-only
solar helper in `../include/atmosphere_math.hpp`. It is intentionally *not*
part of the frozen C ABI or the CTest suite (`cpp/CMakeLists.txt` is frozen and
only collects `cpp/tests/*.cpp` into CTest).

Run from the repository root:

```bash
g++ -std=c++17 -O2 -Icpp/atmosphere/include -Icpp/include \
    cpp/atmosphere/tests/atmosphere_visual_test.cpp \
    -o /tmp/atmosphere_visual_test && /tmp/atmosphere_visual_test
```

It checks the equator/equinox sanity points, two pinned KSFO reference values
shared with `rust/weather/src/visual.rs`, unit-vector consistency, determinism
and finite guards. Fidelity is an **estimated** simplified solar model; see
`../README.md` and `rust/weather/README.md` for the formulas and limitations.
