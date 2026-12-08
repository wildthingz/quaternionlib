# QuaternionLib

**Quaternion → Euler angle conversion that stays continuous through gimbal lock.**

Header-only C++20 (Eigen) with Python bindings. Feed it one orientation per frame, and the yaw/pitch/roll you get back never jump, even when the motion passes straight through pitch ±90°.

![A smooth motion through pitch 90° driving two gimbals](media/gimbal_flip.gif)

> Both gimbals receive the **same orientation** every frame, and both converters return angles that describe it exactly. The left one uses a standard stateless converter (SciPy; Eigen and GLM behave the same way). At pitch 90° it switches to a different but equally valid answer, so its yaw and roll motors are told to turn **180° in a single frame**; the animation pauses and plays that jump in slow motion. QuaternionLib picks the answer that continues the motion, so no motor ever moves more than 2° per frame.

## The problem

Euler angles describe a rotation with three numbers, and no three-number description of 3D rotations is free of singularities. With yaw-pitch-roll (ZYX), the trouble is at pitch ±90° (**gimbal lock**): yaw and roll turn about the same axis, so only their sum or difference is defined.

A stateless converter looks at one orientation at a time, so near the pole it must make an arbitrary choice:

- **Crossing the pole.** Climbing over the top (pitch 88° → 89° → 91°), a stateless converter can't return pitch 91°, because its range is [-90°, 90°]. It returns the equivalent *pitch 89°, yaw + 180°, roll + 180°* instead. Same orientation, but two motors are commanded through half a turn instantly.
- **At the pole.** It fixes one angle (usually roll = 0) and puts everything into the other, so both can jump.
- **Wrapping.** A full turn of yaw comes back as 179° → -179° instead of 179° → 181°.

A controller, motor, filter or animation curve that receives those numbers sees a huge spike that never happened physically.

## What QuaternionLib does

It treats conversion as a time series: each call sees the previous outputs.

1. **Pick the right twin.** Away from the pole, every orientation has two Euler solutions: `(a, b, c)` and `(a+180°, 180°-b, c+180°)` for Tait-Bryan orders, or `(a+180°, -b, c+180°)` for proper Euler. It returns whichever is closer to the previous frame, unwrapped by whole turns, so angles run past ±180° (and pitch past 90°) instead of jumping.
2. **Fill in the free angle at the pole.** When locked, it linearly extrapolates yaw and roll from the last two frames (scaled by `dt` if you pass it), then picks the point on the valid line `gamma = c ± alpha` nearest that prediction.

Every output reproduces the input orientation exactly; the tests check this against SciPy for all 12 orders, including exactly at the singularities.

## Install

**Python** (builds the extension with CMake; needs a C++20 compiler):

```bash
pip install git+https://github.com/wildthingz/quaternionlib
# or, from a clone:
pip install .
```

**C++** (header-only; CMake ≥ 3.21). Uses an installed Eigen 3.4 if it finds one, otherwise downloads the headers:

```cmake
include(FetchContent)
FetchContent_Declare(quaternionlib
    GIT_REPOSITORY https://github.com/wildthingz/quaternionlib
    GIT_TAG master)
FetchContent_MakeAvailable(quaternionlib)   # or: add_subdirectory(path/to/quaternionlib)

target_link_libraries(my_app PRIVATE QuaternionLib::QuaternionLib)
```

As a dependency it builds only the header library: tests and Python bindings are off unless it is the top-level project (`QUATLIB_BUILD_TESTS`, `QUATLIB_BUILD_PYTHON`).

## Usage

### Python

```python
import numpy as np
import quaternionlib as ql

conv = ql.Converter(ql.RotationOrder.ZYX)   # one converter per tracked object

for q, dt in stream:                        # q = [x, y, z, w] (scalar last, like SciPy)
    yaw, pitch, roll = conv.update(q, dt).angles   # radians
```

### C++

```cpp
#include <QuaternionLib/stateful_converter.h>

QuatLib::StatefulConverter<double> conv(QuatLib::RotationOrder::ZYX);

void on_frame(const Eigen::Quaterniond& q, double dt) {
    auto e = conv.update(q, dt);        // e.angles: Eigen::Vector3d, radians
    double yaw = e.angles[0], pitch = e.angles[1], roll = e.angles[2];
}
```

### API

| | |
|---|---|
| `Converter(order, history_size=2)` | `StatefulConverter<T>(order, history_size = 2)`. `history_size` must be ≥ 2; the predictor uses the last two frames. |
| `update(q, dt=1.0)` | Converts one frame. `q` need not be normalized. `dt` is the time since the previous call, in any consistent unit; the default `1.0` means "one frame". |
| `.angles` | Three angles in radians, **in the order the axes are named**: for `ZYX`, `[yaw(Z), pitch(Y), roll(X)]`. Angles are intrinsic (same as SciPy's uppercase sequences). |
| `reset()` | Forget history, e.g. after a teleport or a gap in the data. |
| `set_order(order)` | Switch rotation order; also resets history. |

Invalid input raises `ValueError` in Python and `std::invalid_argument` in C++: a NaN, infinite or zero-length quaternion, a negative or non-finite `dt`, or `history_size < 2`.

For one-off conversion without state, use `QuatLib::Quaternion<T>(q, order).to_eul({})`.

### Rotation orders

All 12 are supported:

```cpp
enum class RotationOrder {
    XYX, YZY, ZXZ, XZX, YXY, ZYZ,   // proper Euler: singular at beta = 0° and 180°
    XYZ, YZX, ZXY, XZY, YXZ, ZYX    // Tait-Bryan:   singular at beta = ±90°
};
```

### Things to know

- **Outputs are unwrapped, not bounded.** After two full turns of yaw you get 720°, not 0°. Wrap them yourself if you need a range.
- **Call it once per frame, in order.** It assumes consecutive calls are neighbouring samples. Call `reset()` after a discontinuity in the input.
- **Sample fast enough.** If the object turns more than about 90° between samples, "the closest solution" is no longer meaningful.
- **Close to the pole, real motion can still be fast.** Passing near (not through) gimbal lock genuinely requires large yaw/roll rates; that is geometry, not a glitch. The library removes the *artificial* jumps.

## Build and test

```bash
python -m pip install pytest numpy scipy
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

The C++ tests use GoogleTest. The Python tests (pytest) check every order against SciPy, both singular values with and without history, smooth random trajectories, and input validation. CI runs on Linux, macOS and Windows.

To regenerate the animation: `pip install . matplotlib pillow scipy && python scripts/make_readme_animation.py`.

## Implementation notes

The base conversion follows Hughes' geometric method for arbitrary rotation sequences (below), with corrections to errors in the paper, extended with the stateful branch selection described above. Each order is described by its axis indices `(i, j, k)`, whether it is proper Euler, and its parity, so all 12 share one code path (`include/QuaternionLib/details/quaternion_impl.h`).

## References

**Code**

- [Ken Shoemake, Graphics Gems IV: Euler angle conversion](https://github.com/erich666/GraphicsGems/tree/master/gemsiv/euler_angle)
- [coderlirui/quat2eul](https://github.com/coderlirui/quat2eul)
- [J. Fuller, SpinCalc](https://github.com/drew-gross/MATLAB/blob/master/AutonomousHw1/ME597-3-SpinCalc/SpinCalc.m)

**Papers and articles**

- [Hughes, Quaternion to/from Euler angle of arbitrary rotation sequence & direction cosine matrix conversion using geometric methods](https://www.researchgate.net/publication/318276971_Quaternion_tofrom_Euler_Angle_of_Arbitrary_Rotation_Sequence_Direction_Cosine_Matrix_Conversion_Using_Geometric_Methods)
- [Slabaugh](https://www.researchgate.net/profile/Thomas-Blesgen/publication/276852668_On_rotation_deformation_zones_for_finite-strain_Cosserat_plasticity/links/55fbe44808ae07629e07c60c/On-rotation-deformation-zones-for-finite-strain-Cosserat-plasticity.pdf)
- [Kuipers](https://www.emis.de/proceedings/Varna/vol1/GEOM09.pdf)
- [Ben-Ari, A tutorial on quaternions](https://www.weizmann.ac.il/sci-tea/benari/sites/sci-tea.benari/files/uploads/softwareAndLearningMaterials/quaternion-tutorial-2-0-1.pdf)
- [Perumal](https://core.ac.uk/download/pdf/228833209.pdf)
- [EuclideanSpace: quaternion to Euler](http://www.euclideanspace.com/maths/geometry/rotations/conversions/quaternionToEuler/index.htm)

**Visualization and converter tools**

- [quaternions.online](https://quaternions.online/)
- [Andre Gaschler's rotation converter](https://www.andre-gaschler.com/rotationconverter/)

## License

[MIT](LICENSE)
