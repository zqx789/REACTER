# FindOMPL.cmake
# Locate OMPL installation

find_path(OMPL_INCLUDE_DIRS ompl/base/SpaceInformation.h
         PATHS ${CMAKE_CURRENT_SOURCE_DIR}/cmake/include
         PATH_SUFFIXES ompl-1.6/ompl)

find_library(OMPL_LIBRARIES
           NAMES libompl.so.1.6.0  libompl.so.17  libompl.so
           PATHS ${CMAKE_CURRENT_SOURCE_DIR}/cmake/lib
           PATH_SUFFIXES lib)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(OMPL DEFAULT_MSG OMPL_LIBRARIES OMPL_INCLUDE_DIRS)

mark_as_advanced(OMPL_INCLUDE_DIRS OMPL_LIBRARIES)
