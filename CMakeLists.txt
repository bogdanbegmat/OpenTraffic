cmake_minimum_required(VERSION 3.24)
set(release_spec "${CMAKE_CURRENT_SOURCE_DIR}/release.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${release_spec}")
file(READ "${release_spec}" release)
string(JSON release_version GET "${release}" version)
project(OpenTraffic VERSION ${release_version} LANGUAGES CXX)

option(OPENTRAFFIC_BUILD_PLUGIN "Build the 3ds Max plug-in" ON)
include(CTest)

if(OPENTRAFFIC_BUILD_PLUGIN)
    if(NOT WIN32 OR NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
        message(FATAL_ERROR "The 3ds Max plug-in requires a 64-bit Windows build with MSVC.")
    endif()
    set(OPENTRAFFIC_MAX_YEAR "" CACHE STRING "Target 3ds Max year from release.json")
    string(JSON OPENTRAFFIC_MAX_RELEASE ERROR_VARIABLE target_error GET "${release}" max "${OPENTRAFFIC_MAX_YEAR}")
    if(target_error)
        message(FATAL_ERROR "Pass -DOPENTRAFFIC_MAX_YEAR=<one of the Max years in release.json>.")
    endif()
    set(MAXSDK "" CACHE PATH "3ds Max SDK root containing include and lib")
    if(NOT EXISTS "${MAXSDK}/include/max.h" OR NOT EXISTS "${MAXSDK}/lib/x64/Release/core.lib")
        message(FATAL_ERROR "Pass -DMAXSDK=<path to the 3ds Max ${OPENTRAFFIC_MAX_YEAR} SDK's maxsdk directory>.")
    endif()

    enable_language(RC)
    configure_file(src/version.h.in opentraffic_version.h @ONLY)
    add_library(OpenTraffic MODULE
        src/plugin.cpp src/utility.rc
        src/scene.cpp src/driving.cpp src/vehicle_dynamics.cpp src/road_model.cpp
        src/suspension.cpp src/fleet_interactions.cpp src/classes.cpp src/classes.rc
        src/vendor_motion.cpp src/bake.cpp src/bake.rc)
    target_compile_features(OpenTraffic PRIVATE cxx_std_20)
    target_compile_definitions(OpenTraffic PRIVATE UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN
        CT_EXPORT_DRIVING _USE_MATH_DEFINES)
    target_compile_options(OpenTraffic PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:/EHsc;/permissive-;/utf-8;/W3;/bigobj>")
    target_include_directories(OpenTraffic PRIVATE "${MAXSDK}/include" "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_directories(OpenTraffic PRIVATE "${MAXSDK}/lib/x64/Release")
    target_link_libraries(OpenTraffic PRIVATE core geom gfx maxutil paramblk2 mesh comctl32)
    # Keep the original module filename for 3ds Max scene and script compatibility.
    set_target_properties(OpenTraffic PROPERTIES PREFIX "" OUTPUT_NAME "CityTraffic" SUFFIX ".dlo")
endif()

if(BUILD_TESTING)
    add_executable(driving_flow tests/driving_flow.cpp src/driving.cpp)
    add_executable(fleet_stops tests/fleet_stops.cpp)
    add_executable(cache_codec tests/cache_codec.cpp)
    foreach(test IN ITEMS driving_flow fleet_stops cache_codec)
        target_compile_features(${test} PRIVATE cxx_std_20)
        target_include_directories(${test} PRIVATE src)
        add_test(NAME ${test} COMMAND ${test})
    endforeach()
endif()
