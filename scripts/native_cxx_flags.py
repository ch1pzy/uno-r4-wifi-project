"""Apply strict C++17 flags exclusively to C++ compilation units in [env:native]."""

Import("projenv")

projenv.Append(
    CXXFLAGS=[
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wshadow",
        "-Wconversion",
        "-Waggregate-return",
        "-fno-exceptions",
        "-fno-rtti",
    ]
)
