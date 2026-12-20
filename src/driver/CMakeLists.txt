cmake_minimum_required (VERSION 3.8)

project(SpaceCalibratorDriver CXX)
message("SpaceCalibrator - Driver")

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# This is your project name
set(TARGET_NAME 01spacecalibrator)

# This is the name that the binary will be called (driver_01spacecalibrator)
set(DRIVER_NAME "driver_${TARGET_NAME}")

if (WIN32)
    foreach(config_type RELEASE RELWITHDEBINFO MINSIZEREL)
        set(CMAKE_CXX_FLAGS_${config_type} "${CMAKE_CXX_FLAGS_${config_type}} /Ob2 /Zc:inline")
        set(CMAKE_SHARED_LINKER_FLAGS_${config_type} "${CMAKE_SHARED_LINKER_FLAGS_${config_type}} /LTCG /OPT:REF /OPT:ICF")
    endforeach()
endif()

function(GroupSourcesByFolder target)
    set(SOURCE_GROUP_DELIMITER "/")
    set(last_dir "")
    set(files "")
    
    get_target_property(sources ${target} SOURCES)
    
    foreach(file ${sources})
        file(RELATIVE_PATH relative_file "${PROJECT_SOURCE_DIR}" ${file})
        get_filename_component(dir "${relative_file}" PATH)
        if(NOT "${dir}" STREQUAL "${last_dir}")
            if(files)
                source_group("${last_dir}" FILES ${files})
            endif()
            set(files "")
        endif()
        set(files ${files} ${file})
        set(last_dir "${dir}")
    endforeach()

    if(files)
        source_group("${last_dir}" FILES ${files})
    endif()
endfunction()


set(OPENVR_LIB_DIR ${CMAKE_SOURCE_DIR}/vendor/openvr)

# If not set, determine the platform architecture
if (NOT PLATFORM)
    if (CMAKE_SIZEOF_VOID_P MATCHES 8)
        set(PLATFORM 64)
    else ()
        set(PLATFORM 32)
    endif ()
endif ()
message(STATUS "Compilation set for ${PLATFORM}bits architectures.")

# OpenVR compatibility checking
if (${CMAKE_SYSTEM_NAME} MATCHES "Linux")
    add_definitions(-DLINUX -DPOSIX)
    
    if (CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
        set(ARCH_TARGET linuxarm64)
        add_definitions(-DLINUXARM64)
    else()
        set(ARCH_TARGET linux64)
        add_definitions(-DLINUX64)
    endif()

    if (${PLATFORM} MATCHES 32)
        message(WARNING "OpenVR x86 binaries not provided on GNU/Linux.")
    endif ()
elseif (${CMAKE_SYSTEM_NAME} MATCHES "Darwin")
    set(CMAKE_MACOSX_RPATH 0)
    add_definitions(-DOSX -DPOSIX)
    set(ARCH_TARGET osx32)

elseif (${CMAKE_SYSTEM_NAME} MATCHES "Windows")
    add_definitions(-D_WIN32)
    set(ARCH_TARGET win${PLATFORM})

    # Binaries path for thirdparties are not generics so we try to guess their suffixes.
    set(WINDOWS_PATH_SUFFIXES win${PLATFORM} Win${PLATFORM} x${PLATFORM})
endif ()

find_library(OPENVR_LIBRARIES
        NAMES
        openvr_api
        PATHS
        ${OPENVR_LIB_DIR}/bin
        ${OPENVR_LIB_DIR}/lib
        PATH_SUFFIXES
        osx${PLATFORM}
        linux${PLATFORM}
        win${PLATFORM}
        NO_DEFAULT_PATH
        NO_CMAKE_FIND_ROOT_PATH
        )

# Add source files
file(GLOB_RECURSE SOURCES_API ${CMAKE_SOURCE_DIR}/src/driver "*.c" "*.h" "*.hpp" "*.cpp")
file(GLOB_RECURSE SOURCES_HEADERS ${CMAKE_SOURCE_DIR}/src/common "*.h" "*.hpp")

foreach(SOURCE IN ITEMS ${SOURCES_API})
    get_filename_component(SOURCE_PATH "${SOURCE}" PATH)
    string(REPLACE "${CMAKE_CURRENT_SOURCE_DIR}" "" GROUP_PATH "${SOURCE_PATH}")
    string(REPLACE "/" "\\" GROUP_PATH "${GROUP_PATH}")
    source_group("${GROUP_PATH}" FILES "${SOURCE}")
endforeach()

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_BINARY_DIR}/${DRIVER_NAME}/bin/${ARCH_TARGET}>)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY $<1:${CMAKE_BINARY_DIR}/${DRIVER_NAME}/bin/${ARCH_TARGET}>)

add_library(SpaceCalibratorDriver SHARED ${SOURCES_API} ${SOURCES_HEADERS})
GroupSourcesByFolder(SpaceCalibratorDriver)

target_include_directories(SpaceCalibratorDriver
	PRIVATE ${CMAKE_SOURCE_DIR}
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/src/driver
	PRIVATE ${OPENVR_LIB_DIR}
    PUBLIC ${CMAKE_SOURCE_DIR}/vendor
	PUBLIC ${CMAKE_SOURCE_DIR}/vendor/openvr/headers
    PUBLIC ${CMAKE_SOURCE_DIR}/vendor/quill/include
    PUBLIC ${CMAKE_SOURCE_DIR}/vendor/fmt/include
    PUBLIC ${CMAKE_SOURCE_DIR}/vendor/glaze/include
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/Vulkan-Headers/include)

target_link_libraries(SpaceCalibratorDriver
    PRIVATE SpaceCalibratorCommon
	PRIVATE ${OPENVR_LIBRARIES}
    PRIVATE fmt
    PRIVATE quill
)

target_compile_definitions(SpaceCalibratorDriver
    PRIVATE $<$<CONFIG:Debug>:_DEBUG>
    PRIVATE $<$<CONFIG:Release>:NDEBUG>
    PRIVATE EIGEN_HAS_STD_RESULT_OF=0
    PRIVATE IS_DRIVER
)

if (WIN32)
    target_include_directories(SpaceCalibratorDriver
        PUBLIC ${CMAKE_SOURCE_DIR}/vendor/minhook/include)

    target_link_libraries(SpaceCalibratorDriver
        PRIVATE minhook
        PRIVATE kernel32 user32 gdi32 winspool comdlg32 advapi32 shell32 ole32 oleaut32 uuid odbc32 odbccp32
    )
    
    target_compile_definitions(SpaceCalibratorDriver
        PRIVATE _WINDOWS
        PRIVATE _USRDLL
        PRIVATE NOMINMAX
        PRIVATE UNICODE
        PRIVATE _CRT_SECURE_NO_WARNINGS
    )
endif()

set_target_properties(SpaceCalibratorDriver PROPERTIES OUTPUT_NAME ${DRIVER_NAME})

if(UNIX AND NOT APPLE)
    # remove lib prefix so that steamvr can find the driver
    set_target_properties(SpaceCalibratorDriver PROPERTIES PREFIX "")
endif()

if (WIN32)
    set_target_properties(SpaceCalibratorDriver PROPERTIES LINK_FLAGS "/SUBSYSTEM:WINDOWS")
endif()

# Copy driver assets to output folder
add_custom_command(
    TARGET SpaceCalibratorDriver
    PRE_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
    ${CMAKE_SOURCE_DIR}/${DRIVER_NAME}
    ${CMAKE_BINARY_DIR}/${DRIVER_NAME}
)