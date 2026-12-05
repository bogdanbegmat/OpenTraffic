# OpenTraffic

OpenTraffic is a native traffic authoring and simulation plug-in for Autodesk 3ds Max 2025 and 2027. Build roads from splines, set up four- or six-wheel vehicles, add traffic controls, and trace or bake the animation in Max. It also opens CityTraffic 2 scenes and plays back their saved motion.

## Install

Choose the tested `CityTraffic.dlo` for your Max year from [dist/dlo](dist/dlo) or download the matching ZIP from the repository's **Releases** page. Close Max and copy the DLO into that version's `Plugins` folder. Use one copy of the plug-in per Max installation. Open **CityTraffic2** from the **Utilities** panel. The module filename, utility name, and scene class IDs retain their CityTraffic 2 names for compatibility.

## Create and simulate traffic

1. Draw road centerline splines and apply **CityTraffic Road (WSM)**. Set lane widths, directions, and speed limits in **Modify**. Use **CityTraffic Cross (WSM)** to configure turns.
2. Select a body and four or six separate wheels in their rest pose, with the vehicle facing world +Y. In **Vehicle Setup**, choose a vehicle type and click **Set Up**. Use **Vehicle Copy** to make more rigs.
3. Add traffic controls as needed. In **Simulation**, select a driving surface and frame range and click **Trace**.
4. Use **Bake** to convert the resulting motion to editable keys.

Save a working copy before tracing an old scene. A fresh Trace replaces the motion for the participating vehicles. Fresh routes and collision timing can differ from CityTraffic 2. CityTraffic 1.x uses a different scene format.

## Build from source

Use Windows x64, Visual Studio 2022 with **Desktop development with C++**, CMake 3.24 or newer, and the Autodesk SDK for the Max year you are building. See the [Autodesk SDK requirements](https://help.autodesk.com/cloudhelp/2027/ENU/MAXDEV-Developer/files/about_the_3ds_max_sdk/sdk_requirements.html).

```powershell
$year = 2027
cmake -S . -B "build/max$year" -G "Visual Studio 17 2022" -A x64 "-DOPENTRAFFIC_MAX_YEAR=$year" "-DMAXSDK=C:/Program Files/Autodesk/3ds Max $year SDK/maxsdk"
cmake --build "build/max$year" --config Release
```

The 2027 example produces `build/max2027/Release/CityTraffic.dlo`. Set `$year` to `2025` for the other build.

## Test

```powershell
ctest --test-dir "build/max$year" -C Release --output-on-failure
py -3 tests/max/run.py "build/max$year/Release/CityTraffic.dlo" fresh --max-year $year
py -3 tests/max/run.py "build/max$year/Release/CityTraffic.dlo" bake_test --max-year $year
```

The C++ tests cover driving, vehicle stops, and the motion cache. To build just those tests without the 3ds Max SDK, configure with `-DOPENTRAFFIC_BUILD_PLUGIN=OFF` in a separate build directory. The Max tests create their own scenes under a disposable profile and print where to find their logs and measurements.

## Prepare a release

Set the project version and supported Max releases in [release.json](release.json). To add a Max year, enter the year and its SDK `MAX_RELEASE` value, then install the matching Max and SDK. The build rejects SDKs for a different year.

With Git and Python 3.10 or later installed, commit the release source and run `py -3 tools/release.py`. The command runs the standalone tests and the Max authoring and bake tests for each target, then writes one ZIP per year plus `SHA256SUMS.txt` and `manifest.json` in `dist/v<version>`.

Copy each verified DLO from its ZIP to `dist/dlo/<year>/CityTraffic.dlo` and commit the updated binaries. The ZIPs, checksums, and manifest in `dist/v<version>` are generated release assets. Attach them to the [GitHub release](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases) for the version tag. The manifest identifies the exact source commit used for the builds.

## License

The OpenTraffic source is available under the [Zero-Clause BSD license](LICENSE).
