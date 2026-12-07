#
# This is the CMake project configuration file for using RiVLib.
#
#           Copyright (c) 2010-2023 Riegl Laser Measurement Systems.

# The authors hereby  grant permission  to use,  and copy this software  for the
# purpose  of enhancing the useability  of  Riegl Laser Measurement Systems GmbH
# instruments you own. You may NOT distribute or modify the software for the use
# in commercial applications without the written consent of RLMS.
#
# In any case copyright notices and  this notice must be  retained in all copies
# verbatim in any distributions.

# IN  NO EVENT SHALL  THE AUTHORS OR  DISTRIBUTORS BE  LIABLE TO  ANY PARTY  FOR
# DIRECT, INDIRECT, SPECIAL,  INCIDENTAL, OR  CONSEQUENTIAL DAMAGES  ARISING OUT
# OF THE USE OF THIS SOFTWARE, ITS  DOCUMENTATION,  OR ANY DERIVATIVES  THEREOF,
# EVEN IF THE AUTHORS HAVE BEEN ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#
# THE AUTHORS AND DISTRIBUTORS SPECIFICALLY DISCLAIM  ANY WARRANTIES, INCLUDING,
# BUT NOT LIMITED TO, THE IMPLIED WARRANTIES  OF MERCHANTABILITY,  FITNESS FOR A
# PARTICULAR PURPOSE,  AND  NON-INFRINGEMENT. THIS SOFTWARE  IS  PROVIDED  ON AN
# "AS IS" BASIS, AND THE AUTHORS  AND DISTRIBUTORS HAVE NO OBLIGATION TO PROVIDE
# MAINTENANCE, SUPPORT, UPDATES, ENHANCEMENTS, OR MODIFICATIONS.

# == Using RiVLib library components: ==
#
#   set(RiVLib_USE_STATIC_RUNTIME   ON) # optional if you need static runtime
#                                       # NOTE: only for scanlib ctrlib
#
#   find_package( RiVLib COMPONENTS scanlib ... ) # specify needed components
#                                                 # one ore more of
#                                                 # scanlib
#                                                 # ctrllib
#                                                 # scanifc
#                                                 # ctrlifc
#
#   include_directories(RiVLib_INCLUDE_DIRS)
#   add_executable( my_app
#        my_app.cpp
#   )
#
#   target_link_libraries( my_app
#       ${RiVLib_SCANLIB_LIBRARY}
#   )
#
# Alternatively:
#
#   find_package( RiVLib COMPONENTS scanlib REQUIRED)
#   add_executable( my_app
#        my_app.cpp
#   )
#   target_link_libraries( my_app
#        RiVLib::scanlib
#    )
#
# == Variables defined by this module: ==
# for each SCANLIB, CTRLLIB, SCANIFC, CTRLIFC
#
# RiVLib_${COMPONENT}_LIBRARY_DEBUG
# RiVLib_${COMPONENT}_LIBRARY_RELEASE
# RiVLib_${COMPONENT}_LIBRARY
#
# RiVLib_INCLUDE_DIRS
#


if(CMAKE_BUILD_TYPE)
    set(_BUILD_TYPE ${CMAKE_BUILD_TYPE})
else()
    set(_BUILD_TYPE Release)
endif()

set(RiVLib_SUPPORTED_COMPONENTS scanlib ctrllib scanifc ctrlifc)

get_filename_component(_IMPORT_PREFIX "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
get_filename_component(_IMPORT_PREFIX ${_IMPORT_PREFIX}/ DIRECTORY)

option(RiVLib_USE_STATIC_RUNTIME "Use static runtime linking. Only if components in [scanlib, ctrllib]" OFF)

if(RiVLib_USE_STATIC_RUNTIME)
    set(_rivlib_release_tag "-s")
    if(WIN32)
        set(_rivlib_debug_tag "-sg")
    else()
        set(_rivlib_debug_tag "-sd")
    endif()
else()
    set(_rivlib_release_tag "")
    if(WIN32)
        set(_rivlib_debug_tag "-g")
    else()
        set(_rivlib_debug_tag "-d")
    endif()
endif()

# Find components
if (RiVLib_FIND_COMPONENTS)
    set(_FIND_COMPONENTS ${RiVLib_FIND_COMPONENTS})
else()
    set(_FIND_COMPONENTS ${RiVLib_SUPPORTED_COMPONENTS})
endif()

foreach(COMPONENT ${_FIND_COMPONENTS})
    string(TOUPPER ${COMPONENT} UPPERCOMPONENT)

    set( RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE "RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE-NOTFOUND" )
    set( RiVLib_${UPPERCOMPONENT}_LIBRARY_RELWITHDEBINFO "RiVLib_${UPPERCOMPONENT}_LIBRARY_RELWITHDEBINFO-NOTFOUND" )
    set( RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG   "RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG-NOTFOUND")
    set( RiVLib_${UPPERCOMPONENT}_LIBRARY         "RiVLib_${UPPERCOMPONENT}_LIBRARY-NOTFOUND" )
    list(APPEND _REQUIRED_VARS "RiVLib_${UPPERCOMPONENT}_LIBRARY"  "RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE" "RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG")

    find_library(RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE
        NAMES   lib${COMPONENT}-mt${_rivlib_release_tag}
                ${COMPONENT}-mt${_rivlib_release_tag}
                lib${COMPONENT}-mt
                ${COMPONENT}-mt
        HINTS  ${_IMPORT_PREFIX}/lib
    )

    if (RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE)
        if (NOT TARGET RiVLib::${COMPONENT})
            add_library(RiVLib::${COMPONENT} UNKNOWN IMPORTED GLOBAL)
            set_property(TARGET RiVLib::${COMPONENT} PROPERTY INTERFACE_INCLUDE_DIRECTORIES ${_IMPORT_PREFIX}/include)
            set_property(TARGET RiVLib::${COMPONENT} PROPERTY IMPORTED_LOCATION_Release ${RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE})
            set_property(TARGET RiVLib::${COMPONENT} PROPERTY IMPORTED_LOCATION_RelWithDebInfo ${RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE})
        endif()
        if (Release STREQUAL _BUILD_TYPE OR RelWithDebInfo STREQUAL _BUILD_TYPE)
           set_property(TARGET RiVLib::${COMPONENT} PROPERTY IMPORTED_LOCATION ${RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE})
           set(RiVLib_${UPPERCOMPONENT}_LIBRARY "${RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE}" )
        endif()

    endif()

    find_library(RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG
        NAMES   lib${COMPONENT}-mt${_rivlib_debug_tag}
                ${COMPONENT}-mt${_rivlib_debug_tag}
                lib${COMPONENT}-mt-d
                ${COMPONENT}-mt-d
                ${COMPONENT}-mt
        HINTS  ${_IMPORT_PREFIX}/lib
    )

    if (RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG)
        if (TARGET RiVLib::${COMPONENT})
            set_property(TARGET RiVLib::${COMPONENT} PROPERTY IMPORTED_LOCATION_Debug ${RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG})
        endif()
        if (Debug STREQUAL _BUILD_TYPE)
            set_property(TARGET RiVLib::${COMPONENT} PROPERTY IMPORTED_LOCATION ${RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG})
            set(RiVLib_${UPPERCOMPONENT}_LIBRARY "${RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG}" )
        endif()
    endif()

    mark_as_advanced(
        RiVLib_${UPPERCOMPONENT}_LIBRARY_RELEASE
        RiVLib_${UPPERCOMPONENT}_LIBRARY_DEBUG
        RiVLib_${UPPERCOMPONENT}_LIBRARY
    )
endforeach(COMPONENT)

# Add dependent library components
if(RiVLib_SCANLIB_LIBRARY_RELEASE)

    foreach(_boostlib_ system thread date_time regex filesystem)
        find_library(_boostlib_found_
            NAMES libriboost_${_boostlib_}-mt${_rivlib_release_tag}
                  riboost_${_boostlib_}-mt${_rivlib_release_tag}
                  libriboost_${_boostlib_}-mt
                  riboost_${_boostlib_}-mt
            HINTS  ${_IMPORT_PREFIX}/lib
        )
        if (_boostlib_found_)
            list(APPEND _LIBRARY_RELEASE ${_boostlib_found_})
        endif()
        unset(_boostlib_found_ CACHE)
    endforeach()

    if (MINGW OR MSVC)
        find_library(_ws2_32_found_ NAMES ws2_32)
        list(APPEND _LIBRARY_RELEASE ${_ws2_32_found_})
        unset(_sw2_32_found_ CACHE)
    endif(MINGW OR MSVC)

    if(UNIX)
        find_library(_pthread_found_ NAMES pthread)
        list(APPEND _LIBRARY_RELEASE ${_pthread_found_})
        unset(_pthread_found_ CACHE)
    endif()

    if (TARGET RiVLib::scanlib)
        set_property(TARGET RiVLib::scanlib PROPERTY INTERFACE_LINK_LIBRARIES_Release ${_LIBRARY_RELEASE})
        set_property(TARGET RiVLib::scanlib PROPERTY INTERFACE_LINK_LIBRARIES_RelWithDebInfo ${_LIBRARY_RELEASE})
    endif()
    list(APPEND RiVLib_SCANLIB_LIBRARY_RELEASE ${_LIBRARY_RELEASE})
    if(Release STREQUAL _BUILD_TYPE OR RelWithDebInfo STREQUAL _BUILD_TYPE)
        if (TARGET RiVLib::scanlib)
            set_property(TARGET RiVLib::scanlib PROPERTY INTERFACE_LINK_LIBRARIES ${_LIBRARY_RELEASE})
        endif()
        list(APPEND RiVLib_SCANLIB_LIBRARY ${_LIBRARY_RELEASE})
    endif()
    unset(_LIBRARY_RELEASE_ CACHE)
endif()

if(RiVLib_SCANLIB_LIBRARY_DEBUG)

    foreach(_boostlib_ system thread date_time regex filesystem)
        find_library(_boostlib_found_
            NAMES libriboost_${_boostlib_}-mt${_rivlib_debug_tag}
                  riboost_${_boostlib_}-mt${_rivlib_debug_tag}
                  libriboost_${_boostlib_}-mt-d
                  riboost_${_boostlib_}-mt-d
                  riboost_${_boostlib_}-mt
            HINTS  ${_IMPORT_PREFIX}/lib
        )
        if(_boostlib_found_)
            list(APPEND _LIBRARY_DEBUG ${_boostlib_found_})
        endif()
        unset(_boostlib_found_ CACHE)
    ENDFOREACH()

    if (MINGW OR MSVC)
        find_library(_ws2_32_found_ NAMES ws2_32)
        list(APPEND _LIBRARY_DEBUG ${_ws2_32_found_})
        unset(_sw2_32_found_ CACHE)
    endif(MINGW OR MSVC)

    if(UNIX)
        find_library(_pthread_found_ NAMES pthread)
        list(APPEND _LIBRARY_DEBUG ${_pthread_found_})
        unset(_pthread_found_ CACHE)
    endif()
    if (TARGET RiVLib::scanlib)
        set_property(TARGET RiVLib::scanlib PROPERTY INTERFACE_LINK_LIBRARIES_Debug ${_LIBRARY_DEBUG})
    endif()
    list(APPEND RiVLib_SCANLIB_LIBRARY_DEBUG ${_LIBRARY_DEBUG})
    if(Debug STREQUAL _BUILD_TYPE)
        if (TARGET RiVLib::scanlib)
            set_property(TARGET RiVLib::scanlib PROPERTY INTERFACE_LINK_LIBRARIES ${_LIBRARY_DEBUG})
        endif()
        list(APPEND RiVLib_SCANLIB_LIBRARY ${_LIBRARY_DEBUG})
    endif()
    unset(_LIBRARY_DEBUG_ CACHE)
endif()

if(RiVLib_CTRLLIB_LIBRARY_RELEASE)
    IF (MINGW OR MSVC)
        find_library(_ws2_32_found_ NAMES ws2_32)
        list(APPEND _LIBRARY_RELEASE ${_ws2_32_found_})
        unset(_sw2_32_found_ CACHE)
    endif()

    if (TARGET RiVLib::ctrllib)
        set_property(TARGET RiVLib::ctrllib PROPERTY INTERFACE_LINK_LIBRARIES_Release ${_LIBRARY_RELEASE})
        set_property(TARGET RiVLib::ctrllib PROPERTY INTERFACE_LINK_LIBRARIES_RelWithDebInfo ${_LIBRARY_RELEASE})
    endif()
    list(APPEND RiVLib_CTRLLIB_LIBRARY_RELEASE ${_LIBRARY_RELEASE})
    if(Release STREQUAL _BUILD_TYPE OR RelWithDebInfo STREQUAL _BUILD_TYPE)
        if (TARGET RiVLib::ctrllib)
            set_property(TARGET RiVLib::ctrllib PROPERTY INTERFACE_LINK_LIBRARIES ${_LIBRARY_RELEASE})
        endif()
        list(APPEND RiVLib_CTRLLIB_LIBRARY ${_LIBRARY_RELEASE})
    endif()

    unset(_LIBRARY_RELEASE CACHE)
endif()

if(RiVLib_CTRLLIB_LIBRARY_DEBUG)
    IF (MINGW OR MSVC)
        find_library(_ws2_32_found_ NAMES ws2_32)
        list(APPEND _LIBRARY_DEBUG ${_ws2_32_found_})
        unset(_sw2_32_found_ CACHE)
    endif()

    if (TARGET RiVLib::ctrllib)
        set_property(TARGET RiVLib::ctrllib PROPERTY INTERFACE_LINK_LIBRARIES_Debug ${_LIBRARY_DEBUG})
    endif()
    list(APPEND RiVLib_CTRLLIB_LIBRARY_DEBUG ${_LIBRARY_DEBUG})
    if(Debug STREQUAL _BUILD_TYPE)
        if (TARGET RiVLib::ctrllib)
            set_property(TARGET RiVLib::ctrllib PROPERTY INTERFACE_LINK_LIBRARIES ${_LIBRARY_DEBUG})
        endif()
        list(APPEND RiVLib_CTRLLIB_LIBRARY ${_LIBRARY_DEBUG})
    endif()

    unset(_LIBRARY_DEBUG CACHE)
endif()

set(RiVLib_INCLUDE_DIRS ${_IMPORT_PREFIX}/include CACHE PATH "Include dircetory" FORCE)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(RiVLib DEFAULT_MSG "${_REQUIRED_VARS}")

unset(_REQUIRED_VARS)
unset(_IMPORT_PREFIX CACHE)
unset(_BUILD_TYPE)
