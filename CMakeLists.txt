cmake_minimum_required(VERSION 3.16.3)
project(simOMPL-2 VERSION 2 LANGUAGES NONE)

# simOMPL-2 is a pure-Lua shim.  Base and geometric planning is provided by the
# ompl-lua LuaRock; this project installs only the CoppeliaSim-bound state
# spaces, state I/O, collision checking, dummy-pair goals and drawing helpers.
#
# Runtime dependency: the ompl-lua LuaRock must be installed in the simulator's
# LuaRocks tree, e.g.:
#   <app>/Contents/Resources/luarocks/share/lua/5.4/ompl.lua
#   <app>/Contents/Resources/luarocks/lib/lua/5.4/ompl/core.so
# CMake installs the Lua files only and does not bundle the rock.

if(NOT COPPELIASIM_INCLUDE_DIR)
    if(DEFINED ENV{COPPELIASIM_ROOT_DIR})
        set(COPPELIASIM_INCLUDE_DIR $ENV{COPPELIASIM_ROOT_DIR}/programming/include)
    else()
        set(COPPELIASIM_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../include)
    endif()
endif()
list(APPEND CMAKE_MODULE_PATH ${COPPELIASIM_INCLUDE_DIR}/cmake)
find_package(CoppeliaSim 4.5.1.7 REQUIRED)

message(STATUS "simOMPL-2: pure-Lua shim (runtime dependency: ompl-lua LuaRock)")

coppeliasim_add_lua(lua/simOMPL-2.lua)
coppeliasim_add_lua_directory(lua/simOMPL-2)
