
function(find_external_dependency PACKAGE_NAME TARGET_NAME INCLUDED_CMAKE_PATH)
    string(TOUPPER ${PACKAGE_NAME} PACKAGE_NAME_UP)
    set(USE_FROM_SYSTEM_OPTION "USE_SYSTEM_${PACKAGE_NAME_UP}")

    # read option safely
    if(DEFINED ${USE_FROM_SYSTEM_OPTION} AND ${${USE_FROM_SYSTEM_OPTION}})
        set(_use_system TRUE)
    else()
        set(_use_system FALSE)
    endif()

    if(_use_system)
        message(STATUS "Looking for system ${PACKAGE_NAME}...")
        find_package(${PACKAGE_NAME} QUIET NO_MODULE)
    endif()

    if(NOT _use_system OR NOT TARGET ${TARGET_NAME})
        if(_use_system)
            message(STATUS "System ${PACKAGE_NAME} not found or target missing, falling back to vendored version")
        else()
            message(STATUS "Using vendored ${PACKAGE_NAME}")
        endif()

        set(${USE_FROM_SYSTEM_OPTION} OFF PARENT_SCOPE)
        include(${INCLUDED_CMAKE_PATH})
    else()
        message(STATUS "Using system ${PACKAGE_NAME}")
        set(${USE_FROM_SYSTEM_OPTION} ON PARENT_SCOPE)
    endif()
endfunction()

find_external_dependency( "tsl-robin-map" "tsl::robin_map" "${CMAKE_CURRENT_SOURCE_DIR}/third_party/tsl_robin.cmake")