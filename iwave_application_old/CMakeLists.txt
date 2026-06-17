######################################################
#                                                    #
# app_video_checker Cmake configuration file  #
#                                                    #
######################################################

message( STATUS " Building Magna iwave_application " )

# Set application sources
set( sources_app
  iwave.c
  dut_can.c 
  sharedlib.c 
  sd.c 
  sdcard.c
  adc.c
  gpio.c
  i2c.c
  gpio_pincfg.c
  gpioirq.cpp
  relay.c
  ethernet_app.c
  Eth_testerapp.c
  diag_app.c
  diag_app.h
  protocol_tools.c
  tpscalibration.c
  power_src_ipc.c
  uart.c
  vision_app.cpp
  xylon_init.cpp
  eth_health.c
  eth_rx_queue.c
  eth_tx_queue.c
  eth_cmd_handler.c
  eth_transport.c
)

set( headers_app
  protocol_tools.h
  gpio.h
  gpio_pincfg.h
  relay.h
  intersoc.h
  ethernet_app.h
  Eth_testerapp.h
  dut_can.h
  can_sock.h
  i2c.h
  sdcard.h
  adc.h
  sd.h
  sharedlib.h
  uart.h
  plusock.h
  common.h
  tpscalibration.h
  power_src_ipc.h
  vision_app.hpp
  eth_cmd_handler.h
  eth_health.h
  eth_rx_queue.h
  eth_transport.h
  eth_tx_queue.h
)

# Set compile language
set_source_files_properties(${sources_app} PROPERTIES LANGUAGE CXX )

add_executable( ${PROJECT_NAME}
    ${sources_app}
    ${headers_app}
)

find_package(PythonInterp 3 REQUIRED)

# Copy the Python script to the build directory
configure_file(${CMAKE_SOURCE_DIR}/magna/iwave_application/can_capture.py ${CMAKE_BINARY_DIR}/magna/iwave_application/can_capture.py COPYONLY)
configure_file(${CMAKE_SOURCE_DIR}/magna/iwave_application/eth_capture.py ${CMAKE_BINARY_DIR}/magna/iwave_application/eth_capture.py COPYONLY)

# Include directories for application
target_include_directories( ${PROJECT_NAME}
    PRIVATE
      ../../libs/video_checker/inc/
      ../../libs/video_checker/src/
      ../../libs/video_checker/src/camera
      ../../libs/video_checker/src/util
      ${LIBDRM_INCLUDE_DIRS}
      ${LIBLOGIISP_INCLUDE_DIRS}
      ${GST_INCLUDE_DIRS}
)

target_compile_options( ${PROJECT_NAME}
    PRIVATE
      -I=/usr/include/drm
      -I=/usr/include/xyl_oslib
)

# Link directories for application
target_link_directories( ${PROJECT_NAME}
    PRIVATE
      ../../libs/video_checker/bin
)

# Link dependency libraries for application
target_link_libraries( ${PROJECT_NAME}
    PRIVATE
      video_checker
      plf+
      drm
      cairo
      logiisp
      xyl_oslib
      pthread
      png
      rt
      pcap
      ${GST_LIBRARIES}
)

# Add gcc sanitizer flags
if( USE_GCC_SANITIZERS )
  # Enable fsanitize and liblsan
  target_compile_options( ${PROJECT_NAME} PRIVATE -fsanitize=leak)
  target_link_libraries( ${PROJECT_NAME} PRIVATE lsan )
endif()

# Set final build artifacts
set_target_properties( ${PROJECT_NAME}
  PROPERTIES
    OUTPUT_NAME ${PROJECT_NAME}
    LINKER_LANGUAGE CXX
)

install( TARGETS ${PROJECT_NAME}
         RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
