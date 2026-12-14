"""PlatformIO post-script to compile shared protocol C sources from ../common."""

import os

Import("env")

common_dir = os.path.abspath(os.path.join(env["PROJECT_DIR"], "..", "common"))
env.BuildSources(
    os.path.join("$BUILD_DIR", "rover_common"),
    common_dir,
    src_filter=["+<*.c>"]
)
