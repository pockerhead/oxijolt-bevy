"""Checks that the crate forwards exactly oxijolt's features under the same names.

Reads `cargo metadata --format-version 1 --no-deps --locked` JSON on stdin and exits 1 with a diff
when the feature map or the oxijolt dependency differs from the expected one.
"""

import json
import sys

PACKAGE = "oxijolt-bevy"

EXPECTED_FEATURES = {
    "default": ["prebuilt"],
    "prebuilt": ["oxijolt/prebuilt"],
    "double-precision": ["oxijolt/double-precision"],
    "cross-platform-deterministic": ["oxijolt/cross-platform-deterministic"],
    "debug-renderer": ["oxijolt/debug-renderer"],
    # A plugin module, not an oxijolt forward: oxijolt's `character` module is unconditional.
    "character": [],
}


def main() -> int:
    metadata = json.load(sys.stdin)
    packages = [p for p in metadata["packages"] if p["name"] == PACKAGE]
    if len(packages) != 1:
        print(f"expected one package {PACKAGE}, found {len(packages)}")
        return 1
    package = packages[0]

    errors = []
    features = package["features"]
    for name in sorted(set(EXPECTED_FEATURES) | set(features)):
        expected = EXPECTED_FEATURES.get(name)
        actual = features.get(name)
        if expected != actual:
            errors.append(f"feature {name!r}: expected {expected}, found {actual}")

    oxijolt = [d for d in package["dependencies"] if d["name"] == "oxijolt" and d["kind"] is None]
    if len(oxijolt) != 1:
        errors.append(f"expected one normal oxijolt dependency, found {len(oxijolt)}")
    else:
        dependency = oxijolt[0]
        if dependency["uses_default_features"] is not False:
            errors.append(
                f"oxijolt uses_default_features: expected False, found {dependency['uses_default_features']}"
            )
        if dependency["features"] != ["glam033"]:
            errors.append(f"oxijolt features: expected ['glam033'], found {dependency['features']}")

    for error in errors:
        print(error)
    if errors:
        return 1
    print("feature forwarding matches oxijolt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
