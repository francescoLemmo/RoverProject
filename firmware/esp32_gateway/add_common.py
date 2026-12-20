"""PlatformIO pre-script to compile shared protocol C sources from ../common
and enforce the embedded C++ subset (-fno-exceptions -fno-rtti) on C++ files.
"""

import os

Import("env")

common_dir = os.path.abspath(os.path.join(env["PROJECT_DIR"], "..", "common"))
env.BuildSources(
    os.path.join("$BUILD_DIR", "rover_common"),
    common_dir,
    src_filter=["+<*.c>"]
)

# Enforce embedded C++ subset (MISRA C++:2023): disable exceptions and RTTI
# strictly on CXXFLAGS so C translation units receive no spurious warnings.
cxxflags = [f for f in env.get("CXXFLAGS", []) if f not in ("-fexceptions", "-frtti")]
if "-fno-exceptions" not in cxxflags:
    cxxflags.append("-fno-exceptions")
if "-fno-rtti" not in cxxflags:
    cxxflags.append("-fno-rtti")
env.Replace(CXXFLAGS=cxxflags)
