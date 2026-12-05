# OpenTraffic

OpenTraffic is a native traffic authoring and simulation plug-in for Autodesk 3ds Max 2027. Build roads from splines, set up four- or six-wheel vehicles, add traffic controls, and trace or bake the animation in Max 2027. It also opens CityTraffic 2 scenes and plays back their saved motion.

## Install

Copy the built `CityTraffic.dlo` into the Max 2027 `Plugins` folder while Max is closed. Use one copy of the plug-in per Max installation. Open **CityTraffic2** from the **Utilities** panel. The module filename, utility name, and scene class IDs retain their CityTraffic 2 names for compatibility.

## Create and simulate traffic

1. Draw road centerline splines and apply **CityTraffic Road (WSM)**. Set lane widths, directions, and speed limits in **Modify**. Use **CityTraffic Cross (WSM)** to configure turns.
2. Select a body and four or six separate wheels in their rest pose, with the vehicle facing world +Y. In **Vehicle Setup**, choose a vehicle type and click **Set Up**. Use **Vehicle Copy** to make more rigs.
3. Add traffic controls as needed. In **Simulation**, select a driving surface and frame range and click **Trace**.
4. Use **Bake** to convert the resulting motion to editable keys.

Save a working copy before tracing an old scene. A fresh Trace replaces the motion for the participating vehicles. Fresh routes and collision timing can differ from CityTraffic 2. CityTraffic 1.x uses a different scene format.

## Build from source

Use Windows x64, Visual Studio 2022 with **Desktop development with C++**, CMake 3.24 or newer, and the Autodesk 3ds Max 2027 SDK installed separately.

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 "-DMAXSDK=C:/Program Files/Autodesk/3ds Max 2027 SDK/maxsdk"
cmake --build build --config Release
```

The plug-in is at `build/Release/CityTraffic.dlo`.

## Test

```powershell
ctest --test-dir build -C Release --output-on-failure
py -3 tests/max/run.py build/Release/CityTraffic.dlo fresh
py -3 tests/max/run.py build/Release/CityTraffic.dlo bake_test
```

The C++ tests cover driving, vehicle stops, and the motion cache. To build just those tests without the 3ds Max SDK, configure with `-DOPENTRAFFIC_BUILD_PLUGIN=OFF` in a separate build directory. The Max tests create their own scenes under a disposable profile and print where to find their logs and measurements.

## Project status

The OpenTraffic source is available under the [Zero-Clause BSD license](LICENSE).
