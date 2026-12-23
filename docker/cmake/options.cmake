# Included after each project() call through CMAKE_PROJECT_INCLUDE.
# DEBUG enables the repository's own per-step timers (include/timer.h);
# PCL 1.10 needs C++14 (CMakeLists.txt sets C++11).
add_definitions(-DDEBUG)
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-std=c++14>)
include_directories(SYSTEM ${CMAKE_CURRENT_LIST_DIR}/shim)
