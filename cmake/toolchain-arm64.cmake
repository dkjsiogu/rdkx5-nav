# 交叉编译到 RDK X5 (aarch64, Ubuntu 22.04)。clang + lld, 头文件和 libstdc++ 取自一份 arm64 Ubuntu 22.04 sysroot。
# 本机用的是从 Jetson (JetPack 6 = Ubuntu 22.04) 同步下来的那份; 以后也可以换成从 RDK 板子同步的:
#   rsync -a --relative 板子:/lib 板子:/usr/include 板子:/usr/lib <目录>
#   RDK_SYSROOT=<目录> tools/cross_arm64.sh
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

if(DEFINED ENV{RDK_SYSROOT})
  set(_sysroot "$ENV{RDK_SYSROOT}")
else()
  set(_sysroot "$ENV{HOME}/nvidia/sysroot-jp621")
endif()
if(NOT EXISTS "${_sysroot}/usr/include")
  message(FATAL_ERROR "找不到 arm64 sysroot: ${_sysroot} (设环境变量 RDK_SYSROOT)")
endif()

set(CMAKE_SYSROOT "${_sysroot}")
set(CMAKE_LIBRARY_ARCHITECTURE aarch64-linux-gnu)
set(CMAKE_C_COMPILER clang)
set(CMAKE_CXX_COMPILER clang++)
set(CMAKE_C_COMPILER_TARGET aarch64-linux-gnu)
set(CMAKE_CXX_COMPILER_TARGET aarch64-linux-gnu)
set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-a55")
set(CMAKE_CXX_FLAGS_INIT "-mcpu=cortex-a55")
set(CMAKE_EXE_LINKER_FLAGS_INIT "-fuse-ld=lld -Wl,--allow-shlib-undefined")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-fuse-ld=lld")

set(CMAKE_FIND_ROOT_PATH "${CMAKE_SYSROOT}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
# 电脑上用 qemu 跑 arm64 的测试
set(CMAKE_CROSSCOMPILING_EMULATOR "qemu-aarch64;-L;${_sysroot}")
