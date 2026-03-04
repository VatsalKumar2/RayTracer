import os
import glob

env = Environment(ENV=os.environ)

env.Append(LIBS=["png16"])
env.Append(CXXFLAGS=["-I/usr/include/libpng12"])
env.Append(CXXFLAGS=["-std=c++17", "-g", "-Wall", "-O3", "-l/usr/include/libpng16"])

sources = glob.glob("*.cpp")

if "lodepng.cpp" not in sources:
    sources.append("lodepng.cpp")

env.Program("ray_tracer", sources)
