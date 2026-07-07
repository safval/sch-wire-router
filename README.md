# sch-wire-router

An **orthogonal auto-router** for schematic / P&ID-style diagrams, written as a
dependency-free C++17 library. It automatically routes wires (nets) between
terminals with 90° bends only, routing *around* component bodies and any
hand-drawn, arbitrary-angle lines already present in the diagram.

Intended to be embeddable — pure standard C++ with no I/O or platform calls in
the core.

This project was developed with the assistance of [Claude Code](https://claude.com/claude-code).

## Usage

```cpp
#include <schwire/Router.hpp>
using namespace schwire;

Router r{Rect{{0, 0}, {100, 100}}, /*pitch=*/2.5};
r.addComponent(Rect{{10, 40}, {30, 60}});   // pump body
r.addComponent(Rect{{70, 40}, {90, 60}});   // valve body
r.addSegment({{40, 10}, {60, 35}});         // hand-drawn any-angle line

RoutedWire w = r.route({{30, 50}, {70, 50}});   // pin-to-pin (on body edges)
if (w.ok)
    draw(w.polyline);   // orthogonal corner vertices, snapped to the grid
```

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

## Layout

```
include/schwire/   public headers
src/               implementation
tests/             assert-based tests wired into CTest
examples/          demo: routes a hydraulic circuit, emits SVG
```
