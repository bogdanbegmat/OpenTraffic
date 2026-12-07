"""Build, qualify and package every Max version listed in release.json."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
MAX_TESTS = ("fresh", "bake_test", "viewport_guides")


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def checked_commit():
    if git("status", "--porcelain"):
        raise SystemExit("Commit the release source before building packages.")
    return git("rev-parse", "HEAD")


def run(*args):
    subprocess.run(args, cwd=ROOT, check=True)


def sha256(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def build_and_test(year, autodesk, build):
    host = autodesk / f"3ds Max {year}"
    sdk = autodesk / f"3ds Max {year} SDK" / "maxsdk"
    run(
        "cmake", "-S", str(ROOT), "-B", str(build), "-G", "Visual Studio 17 2022", "-A", "x64",
        f"-DOPENTRAFFIC_MAX_YEAR={year}", f"-DMAXSDK={sdk}",
    )
    run("cmake", "--build", str(build), "--config", "Release", "--parallel")
    run("ctest", "--test-dir", str(build), "-C", "Release", "--output-on-failure")
    binary = build / "Release" / f"OpenTraffic{year}.dlo"
    digest = sha256(binary)
    receipts = {}
    for case in MAX_TESTS:
        output = build / case
        run(
            sys.executable, str(ROOT / "tests" / "max" / "run.py"),
            str(binary), case, "--max-year", year, "--max-home", str(host), "--output", str(output),
        )
        report = json.loads((output / "result.json").read_text(encoding="utf-8"))
        if report["dlo_sha256"] != digest or sha256(binary) != digest:
            raise SystemExit(f"The DLO changed while testing Max {year}.")
        receipts[case] = report["max_version"]
    return binary, digest, receipts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--autodesk-root", type=Path,
        default=Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Autodesk",
        help="Directory holding the Max and matching SDK installations",
    )
    args = parser.parse_args()
    commit = checked_commit()
    spec = json.loads((ROOT / "release.json").read_text(encoding="utf-8"))
    version = spec["version"]
    dist = ROOT / "dist"
    dist.mkdir(exist_ok=True)
    output = dist / f"v{version}"
    if output.exists():
        raise SystemExit(f"Release packages already exist at {output}.")
    builds = ROOT / "build"
    builds.mkdir(exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=f"release-{version}-", dir=builds))
    print(f"Release build and test receipts: {work}", flush=True)

    assets = {}
    with tempfile.TemporaryDirectory(prefix=".staging-", dir=dist) as staging:
        packages = Path(staging) / output.name
        packages.mkdir()
        for year in sorted(spec["max"]):
            binary, digest, host_tests = build_and_test(year, args.autodesk_root.resolve(), work / year)
            asset = packages / binary.name
            shutil.copyfile(binary, asset)
            if sha256(asset) != digest:
                raise SystemExit(f"The downloadable DLO differs from the tested build for Max {year}.")
            assets[year] = {
                "asset": asset.name, "dlo_sha256": digest,
                "max_sdk_release": spec["max"][year], "ctest": "passed", "max_tests": host_tests,
            }
        if checked_commit() != commit:
            raise SystemExit("The source commit changed while building the release.")
        checksums = "".join(f"{row['dlo_sha256']}  {row['asset']}\n" for row in assets.values())
        (work / "SHA256SUMS.txt").write_text(checksums, encoding="ascii", newline="\n")
        manifest = {"version": version, "source_commit": commit, "targets": assets}
        (work / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        packages.rename(output)
    print(f"Ready for GitHub Releases: {output}")


if __name__ == "__main__":
    main()
