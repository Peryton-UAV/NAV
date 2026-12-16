# ============================================================================
# Peryton GCS: QGroundControl custom plugin adding the SLAM view.
# Copied into the QGC source tree as `custom/` by gcs/build.sh (or CI).
# ============================================================================

message(STATUS "QGC: Adding Peryton GCS custom plugin")

list(APPEND CUSTOM_RESOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/custom.qrc
)
set(QGC_RESOURCES ${QGC_RESOURCES} ${CUSTOM_RESOURCES} CACHE STRING "Paths to .qrc Resources" FORCE)

set(CUSTOM_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/PerytonPlugin.cc
    ${CMAKE_CURRENT_SOURCE_DIR}/src/PerytonPlugin.h
    ${CMAKE_CURRENT_SOURCE_DIR}/src/Slam/SlamLink.cc
    ${CMAKE_CURRENT_SOURCE_DIR}/src/Slam/SlamLink.h
    CACHE INTERNAL "" FORCE
)

set(CUSTOM_LIBRARIES
    Qt6::Network
    Qt6::Quick
    CACHE INTERNAL "" FORCE
)

set(CUSTOM_INCLUDE_DIRECTORIES
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/Slam
    CACHE INTERNAL "" FORCE
)

set(CUSTOM_DEFINITIONS
    QGC_CUSTOM_BUILD
    CUSTOMHEADER="PerytonPlugin.h"
    CUSTOMCLASS=PerytonPlugin
    CACHE INTERNAL "" FORCE
)

set(CUSTOM_QT_COMPONENTS
    Core
    Network
    Quick
    CACHE INTERNAL "" FORCE
)
