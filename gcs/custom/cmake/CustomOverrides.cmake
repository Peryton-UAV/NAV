# Peryton branding. Everything else stays stock QGroundControl.
set(_peryton_deploy "${CMAKE_CURRENT_LIST_DIR}/../deploy")

set(QGC_APP_NAME "Peryton" CACHE STRING "App Name" FORCE)
set(QGC_APP_DESCRIPTION "Peryton ground control with SLAM navigation" CACHE STRING "Application description" FORCE)
set(QGC_ORG_NAME "Peryton" CACHE STRING "Organization name" FORCE)
set(QGC_PACKAGE_NAME "in.peryton.gcs" CACHE STRING "Package identifier" FORCE)
set(QGC_ANDROID_PACKAGE_NAME "in.peryton.gcs" CACHE STRING "Android package identifier" FORCE)

# Release build: no "Daily" suffix in the window title
set(QGC_STABLE_BUILD ON CACHE BOOL "Stable release build" FORCE)

# Icons and installer artwork
set(QGC_WINDOWS_ICON_PATH "${_peryton_deploy}/windows/Peryton.ico" CACHE FILEPATH "Windows application icon" FORCE)
set(QGC_WINDOWS_INSTALL_HEADER_PATH "${_peryton_deploy}/windows/installheader.bmp" CACHE FILEPATH "Windows installer header image" FORCE)
set(QGC_APPIMAGE_ICON_256_PATH "${_peryton_deploy}/linux/Peryton_256.png" CACHE FILEPATH "AppImage 256x256 icon path" FORCE)
set(QGC_APPIMAGE_ICON_SCALABLE_PATH "${_peryton_deploy}/linux/Peryton.svg" CACHE FILEPATH "AppImage SVG icon path" FORCE)
