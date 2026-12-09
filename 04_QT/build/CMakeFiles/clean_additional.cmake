# Additional clean files
cmake_minimum_required(VERSION 3.16)

if("${CONFIG}" STREQUAL "" OR "${CONFIG}" STREQUAL "Release")
  file(REMOVE_RECURSE
  "BFSK_SerialTool_autogen"
  "CMakeFiles\\BFSK_SerialTool_autogen.dir\\AutogenUsed.txt"
  "CMakeFiles\\BFSK_SerialTool_autogen.dir\\ParseCache.txt"
  )
endif()
