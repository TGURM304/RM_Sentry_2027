cmake_minimum_required(VERSION 3.22)
project(bsp VERSION 0.0.1 LANGUAGES C CXX ASM)

if(TARGET USB_Device_Library)
    message(FATAL_ERROR "Disable CubeMX USB_DEVICE and OTG_HS IRQ handler generation for CherryUSB.")
endif()
set(CHERRYUSB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/cherryusb")

file(GLOB_RECURSE SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/flash/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/segger/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/segger/*.S"
    "${CHERRYUSB_DIR}/core/usbd_core.c"
    "${CHERRYUSB_DIR}/class/cdc/usbd_cdc_acm.c"
    "${CHERRYUSB_DIR}/port/dwc2/usb_dc_dwc2.c"
    "${CHERRYUSB_DIR}/port/dwc2/usb_glue_st.c"
)

add_library(bsp STATIC ${SOURCES})
target_include_directories(bsp
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/segger>
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/segger/Config>
    PRIVATE ${CHERRYUSB_DIR}/common
    PRIVATE ${CHERRYUSB_DIR}/core
    PRIVATE ${CHERRYUSB_DIR}/class/cdc
    PRIVATE ${CHERRYUSB_DIR}/class/hub
    PRIVATE ${CHERRYUSB_DIR}/port/dwc2
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/internal/cherryusb
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/internal
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/flash/w25q64
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/flash/easyflash
)

target_link_libraries(bsp PUBLIC stm32cubemx m)

set_target_properties(bsp PROPERTIES
        C_STANDARD 17
        CXX_STANDARD 23
        CXX_STANDARD_REQUIRED YES
        POSITION_INDEPENDENT_CODE NO
)
