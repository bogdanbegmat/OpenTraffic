# OpenTraffic

OpenTraffic is an independent reimplementation of CityTraffic for Autodesk 3ds Max 2025 and 2027. Build roads from splines, set up four- or six-wheel vehicles, add traffic controls, and trace or bake the animation in Max. It also opens CityTraffic 2 scenes and plays back their saved motion.

## Install

Choose `OpenTraffic2025.dlo` or `OpenTraffic2027.dlo` from [dist/dlo](dist/dlo) or the repository's **Releases** page. Close Max and place the DLO in the matching version's `Plugins` folder. If upgrading from a build named `CityTraffic.dlo`, remove that file from the folder first so Max loads a single copy. Open **OpenTraffic** from the **Utilities** panel. In release v1.2.7, the utility is listed as **CityTraffic2**.

## Create and simulate traffic

1. Draw road centerline splines and apply **OpenTraffic Road (WSM)**. Set lane widths, directions, and speed limits in **Modify**. Use **OpenTraffic Cross (WSM)** to configure turns.
2. Select a body and four or six separate wheels in their rest pose, with the vehicle facing world +Y. In **Vehicle Setup**, choose a vehicle type and click **Set Up**. Use **Vehicle Copy** to make more rigs.
3. Add traffic controls as needed. In **Simulation**, select a driving surface and frame range and click **Trace**.
4. Use **Bake** to convert the resulting motion to editable keys.

Save a working copy before tracing an old scene. If **Surface** says **Pick surface**, click it and pick the mesh the wheels should drive on. This selection is saved with the scene and survives **Reset**. A fresh Trace replaces the motion for the participating vehicles. Fresh routes and collision timing can differ from CityTraffic 2. CityTraffic 1.x uses a different scene format.

## Build from source

Use Windows x64, Visual Studio 2022 with **Desktop development with C++**, CMake 3.24 or newer, and the Autodesk SDK for the Max year you are building. See the [Autodesk SDK requirements](https://help.autodesk.com/cloudhelp/2027/ENU/MAXDEV-Developer/files/about_the_3ds_max_sdk/sdk_requirements.html).

```powershell
$year = 2027
cmake -S . -B "build/max$year" -G "Visual Studio 17 2022" -A x64 "-DOPENTRAFFIC_MAX_YEAR=$year" "-DMAXSDK=C:/Program Files/Autodesk/3ds Max $year SDK/maxsdk"
cmake --build "build/max$year" --config Release
```

The 2027 example produces `build/max2027/Release/OpenTraffic2027.dlo`. Set `$year` to `2025` for the other build.

## Test

```powershell
ctest --test-dir "build/max$year" -C Release --output-on-failure
py -3 tests/max/run.py "build/max$year/Release/OpenTraffic$year.dlo" fresh --max-year $year
py -3 tests/max/run.py "build/max$year/Release/OpenTraffic$year.dlo" bake_test --max-year $year
```

The C++ tests cover driving, vehicle stops, and the motion cache. To build just those tests without the 3ds Max SDK, configure with `-DOPENTRAFFIC_BUILD_PLUGIN=OFF` in a separate build directory. The Max tests create their own scenes under a disposable profile and print where to find their logs and measurements.

To check an original CityTraffic scene, run the same Max test command with `imported_surface` and add `--scene "path/to/scene.max" --surface "ground node name"`. It opens a private copy, tries Trace before and after Reset with the surface unset, then picks the mesh and traces the fleet.

## Prepare a release

Set the project version and supported Max releases in [release.json](release.json). To add a Max year, enter the year and its SDK `MAX_RELEASE` value, then install the matching Max and SDK. The build rejects SDKs for a different year.

With Git and Python 3.10 or later installed, commit the release source and run `py -3 tools/release.py`. The command runs the standalone tests and the Max authoring and bake tests for each target, then writes one DLO per year in `dist/v<version>`. It keeps test receipts and checksums with the local build.

Copy the verified DLOs to `dist/dlo/` and commit the updated binaries. Attach the DLOs to the [GitHub release](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases) for the version tag.

## License

OpenTraffic on `main` uses the [MIT License](LICENSE). New DLOs include the license text in their Windows resources. The v1.2.7 downloads were released under the [Zero-Clause BSD license](https://github.com/bogdanbegmat/OpenTraffic/blob/v1.2.7/LICENSE).
