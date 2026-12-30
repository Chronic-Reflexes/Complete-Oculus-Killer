cmake_minimum_required(VERSION 3.20)
project(deoculus_driver C CXX)
set(CMAKE_CXX_STANDARD 17)

include(FetchContent)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(HIDAPI_BUILD_HIDTEST OFF CACHE BOOL "" FORCE)
FetchContent_Declare(hidapi
  GIT_REPOSITORY https://github.com/libusb/hidapi.git
  GIT_TAG hidapi-0.14.0
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(hidapi)

add_library(driver_deoculus SHARED src/driver_main.cpp src/rift_s_device.cpp src/rift_s_camera.cpp src/slam_tracker.cpp src/rift_s_controllers.cpp src/constellation.cpp src/vk_blob.cpp)
target_include_directories(driver_deoculus PRIVATE include src "C:/VulkanSDK/1.4.363.0/Include")
target_link_libraries(driver_deoculus PRIVATE hidapi::hidapi mfplat mf mfreadwrite mfuuid ole32)
target_compile_definitions(driver_deoculus PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
set_target_properties(driver_deoculus PROPERTIES PREFIX "")
set(OUT ${CMAKE_CURRENT_SOURCE_DIR}/../driver/deoculus/bin/win64)
if(DEOCULUS_DLL_DIR)
  set(OUT ${DEOCULUS_DLL_DIR})
endif()
foreach(cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
  set_target_properties(driver_deoculus PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY_${cfg} ${OUT}
    LIBRARY_OUTPUT_DIRECTORY_${cfg} ${OUT})
endforeach()
