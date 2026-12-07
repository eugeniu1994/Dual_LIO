# $Id: CMakeLists.txt 1059 2014-07-09 08:26:09Z RS $
# This is the CMake project file for configuration of the RiVLib examples.
#
#           Copyright (c) 2015 - 2023 Riegl Laser Measurement Systems.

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

# This file is the input description for CMake, a tool which is able to
# generate build environments for various compilers.
# You can obtain a copy of CMake at http://www.cmake.org
# It is recommended to use the graphical tool from CMake to do the
# configuration. First you have to specify the source directory i.e. where
# the RiVlib examples are. Next you specify a directory where you want your
# build to take place. Typically this is the directory where the project files
# of your IDE will be created.
#
# Since CMake nowadays is supported by the mainstream IDE's chances are godd
# that you can load the CMakeList.txt file directly into your IDE.
#
# For detailed instructions of how to use CMake please read their documentation.

cmake_minimum_required(VERSION 3.5)

project(RiVLib_examples)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED on)

find_package(RiVLib
    COMPONENTS scanlib scanifc ctrllib ctrlifc REQUIRED
)

#
# Example programs
#

add_executable(ctrlifc_demo1
    ctrlifc_demo1.c
)
target_link_libraries(ctrlifc_demo1
    RiVLib::ctrlifc
)
install(TARGETS ctrlifc_demo1)

add_executable(ctrllib_demo2
    ctrllib_demo2.cpp
)
target_link_libraries( ctrllib_demo2
    RiVLib::ctrllib
    RiVLib::scanlib
)
install(
    TARGETS ctrllib_demo2
)

add_executable(ctrllib_demo3
    ctrllib_demo3.cpp
)
target_link_libraries( ctrllib_demo3
    RiVLib::ctrllib
    RiVLib::scanlib
)
install(
    TARGETS ctrllib_demo3
)

add_executable(pointcloudcpp
    pointcloudcpp.cpp
)
target_link_libraries(pointcloudcpp
    RiVLib::scanlib
)
install(
    TARGETS pointcloudcpp
)

add_executable(rxp_record
    rxp_record.cpp
)
target_link_libraries(rxp_record
    RiVLib::scanlib
)
install(
    TARGETS rxp_record
)

add_executable(pointclouddll
    pointclouddll.c
)
target_link_libraries(pointclouddll
    RiVLib::scanifc
)
install(
    TARGETS pointclouddll
)
