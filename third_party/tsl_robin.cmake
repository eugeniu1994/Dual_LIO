# third_party/tsl_robin.cmake
message(STATUS "Fetching vendored tsl::robin_map...")

include(FetchContent)
set(TSL_ROBIN_MAP_ENABLE_INSTALL OFF)

FetchContent_Declare(
    tessil
    SYSTEM
    URL https://github.com/Tessil/robin-map/archive/refs/tags/v1.2.1.tar.gz
)
FetchContent_MakeAvailable(tessil)

if(NOT TARGET tsl::robin_map AND TARGET tessil)
    add_library(tsl::robin_map ALIAS tessil)
endif()