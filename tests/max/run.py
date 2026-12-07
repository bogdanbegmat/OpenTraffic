"""Run an OpenTraffic scene test in a disposable 3ds Max profile."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    spec = Path(__file__).resolve().parents[2] / "release.json"
    targets = json.loads(spec.read_text(encoding="utf-8"))["max"]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plugin", type=Path)
    parser.add_argument("case", choices=("fresh", "bake_test", "imported_surface", "viewport_guides"))
    parser.add_argument("--scene", type=Path, help="Original CityTraffic scene for imported_surface")
    parser.add_argument("--surface", help="Driving surface node name in that scene")
    parser.add_argument("--max-year", choices=sorted(targets), required=True)
    parser.add_argument("--max-home", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.case == "imported_surface" and not (args.scene and args.scene.is_file() and args.surface):
        parser.error("imported_surface requires --scene and --surface")
    host = args.max_home or (
        Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Autodesk" / f"3ds Max {args.max_year}"
    )
    exe = host.resolve() / "3dsmax.exe"
    if not exe.is_file() or not args.plugin.is_file():
        parser.error(f"Pass the OpenTraffic DLO and the location of 3ds Max {args.max_year}.")

    script = Path(__file__).with_name(f"{args.case}.py").resolve()
    if args.output:
        work = args.output.resolve()
        work.mkdir(parents=True)
    else:
        work = Path(tempfile.mkdtemp(prefix=f"opentraffic-{args.max_year}-{args.case}-"))
    env = {
        key: value for key, value in os.environ.items()
        if not key.upper().startswith(("ADSK_3DSMAX_", "CT_", "CUUB_", "QT_"))
        and key.upper() != "PYTHONPATH"
    }
    for key, name in {
        "ADSK_3DSMAX_APPDATA_DIR": "profile",
        "ADSK_3DSMAX_USERSETTINGS_DIR": "settings",
        "ADSK_3DSMAX_USERTOOLS_DIR": "tools",
        "ADSK_3DSMAX_PROJECT_FOLDER_DIR": "project",
        "ADSK_3DSMAX_AUTOBACKUP_DIR": "autoback",
        "ADSK_3DSMAX_PLUGINS_ADDON_DIR": "plugins",
        "APPDATA": "roaming",
        "LOCALAPPDATA": "local",
        "TEMP": "temp",
        "TMP": "temp",
    }.items():
        folder = work / name
        folder.mkdir(exist_ok=True)
        env[key] = str(folder)

    env["CT_PROOF"] = str(work)
    env["CT_MAX_RELEASE"] = str(targets[args.max_year])
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    if args.case == "imported_surface":
        scene = work / "Imported input.max"
        shutil.copy2(args.scene, scene)
        env["CT_SCENE"] = str(scene)
        env["CT_SURFACE"] = args.surface
    if args.case == "bake_test":
        env["CT_BAKE_IDLE"] = "1"
    plugin_dir = work / "plugins"
    plugin = plugin_dir / args.plugin.name
    shutil.copy2(args.plugin, plugin)
    env["CT_PLUGIN"] = str(plugin)
    ini = work / "plugins.ini"
    ini.write_text(f"[Directories]\nOpenTraffic={plugin_dir}\\\n[Help]\n", encoding="utf-8")

    runner = work / "start-test.py"
    runner.write_text(
        "import os\n"
        "import runpy\n"
        "import traceback\n"
        "from pymxs import runtime as rt\n"
        "exit_code = 0\n"
        "try:\n"
        f"    runpy.run_path({str(script)!r}, run_name='__main__')\n"
        "except BaseException:\n"
        "    traceback.print_exc()\n"
        "    exit_code = 1\n"
        "finally:\n"
        "    if exit_code or os.environ.get('CT_BAKE_IDLE') != '1':\n"
        "        rt.execute(f'quitMAX #noPrompt exitCode:{exit_code}')\n",
        encoding="utf-8",
    )
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = 4  # Show without activating the window.
    print(f"Test files: {work}", flush=True)
    with (work / "stdout.log").open("wb") as log:
        result = subprocess.run(
            [str(exe), "-q", "-silent", "-p", str(ini), "-U", "PythonHost", str(runner)],
            cwd=work, env=env, stdout=log, stderr=subprocess.STDOUT, startupinfo=startup, timeout=180,
        )
    receipt = work / "result.json"
    if not receipt.is_file():
        raise SystemExit(f"Max exited with code {result.returncode} before writing {receipt}")
    report = json.loads(receipt.read_text(encoding="utf-8"))
    if (
        result.returncode or report.get("success") is not True
        or report["max_version"][0] != targets[args.max_year]
        or Path(report["loaded_dlo"]).resolve() != plugin.resolve()
        or report["dlo_sha256"] != hashlib.sha256(args.plugin.read_bytes()).hexdigest()
    ):
        raise SystemExit(f"Test failed (Max exit {result.returncode:#x}). See {receipt}")
    print(f"{args.case}: passed")


if __name__ == "__main__":
    main()
