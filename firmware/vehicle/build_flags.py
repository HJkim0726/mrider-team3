Import("env")

# micro_ros_platformio constructs its CMake toolchain from CCFLAGS.
env.Append(CCFLAGS=["-D_POSIX_TIMERS=1"])
