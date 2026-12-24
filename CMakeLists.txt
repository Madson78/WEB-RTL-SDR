cmake_minimum_required(VERSION 3.16)
project(radiola_linux LANGUAGES C CXX)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CPP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/app/src/main/cpp)
set(LIBUSB_DIR ${CPP_DIR}/third_party/libusb)
set(RTL_DIR ${CPP_DIR}/third_party/rtl_sdr_blog)

add_library(usb1 STATIC
    ${LIBUSB_DIR}/libusb/core.c
    ${LIBUSB_DIR}/libusb/descriptor.c
    ${LIBUSB_DIR}/libusb/hotplug.c
    ${LIBUSB_DIR}/libusb/io.c
    ${LIBUSB_DIR}/libusb/sync.c
    ${LIBUSB_DIR}/libusb/strerror.c
    ${LIBUSB_DIR}/libusb/os/linux_usbfs.c
    ${LIBUSB_DIR}/libusb/os/events_posix.c
    ${LIBUSB_DIR}/libusb/os/threads_posix.c
    ${LIBUSB_DIR}/libusb/os/linux_netlink.c
)
target_include_directories(usb1 PUBLIC
    ${LIBUSB_DIR}/libusb
    ${LIBUSB_DIR}/libusb/os
    ${LIBUSB_DIR}/android
)
target_compile_options(usb1 PRIVATE -fvisibility=hidden)

add_library(rtlsdr STATIC
    ${RTL_DIR}/src/librtlsdr.c
    ${RTL_DIR}/src/tuner_e4k.c
    ${RTL_DIR}/src/tuner_fc0012.c
    ${RTL_DIR}/src/tuner_fc0013.c
    ${RTL_DIR}/src/tuner_fc2580.c
    ${RTL_DIR}/src/tuner_r82xx.c
)
target_include_directories(rtlsdr PUBLIC ${RTL_DIR}/include)
target_link_libraries(rtlsdr PUBLIC usb1)

set(MBE_DIR ${CPP_DIR}/third_party/mbelib)
add_library(mbe STATIC ${MBE_DIR}/mbelib.c ${MBE_DIR}/ecc.c ${MBE_DIR}/ambe3600x2450.c)
target_compile_options(mbe PRIVATE -O3 -fvisibility=hidden)

add_library(sdr_linux SHARED
    linux_bridge.cpp
    websdr_codec.cpp
    ${CPP_DIR}/wfm_demodulator.cpp
    ${CPP_DIR}/am_demodulator.cpp
    ${CPP_DIR}/lora/decoder.cpp
    ${CPP_DIR}/dmr/protocol.cpp
    ${CPP_DIR}/dmr/decoder.cpp
    ${CPP_DIR}/dmr/voice.cpp
)
target_include_directories(sdr_linux PRIVATE
    ${CPP_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/generated
)
target_compile_options(sdr_linux PRIVATE -O3)
target_link_libraries(sdr_linux PRIVATE rtlsdr mbe m pthread)
