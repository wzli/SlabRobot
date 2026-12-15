cmake_minimum_required(VERSION 3.12)

project(slab)

set(SLAB_SOURCES src/slab.c src/py_lib.c)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include/slab_nn_weights.h")
  list(APPEND SLAB_SOURCES src/slab_ai_ctrl.c)
endif()

add_library(${CMAKE_PROJECT_NAME} SHARED ${SLAB_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PUBLIC include)
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -fPIC -Wall -Wextra -Wpedantic -Wshadow)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE m)

file(GLOB headers include/*.h)
add_custom_command(
  OUTPUT lib${CMAKE_PROJECT_NAME}_py.py
  COMMAND ctypesgen -l lib${CMAKE_PROJECT_NAME}.so --output=lib${CMAKE_PROJECT_NAME}_py.py ${headers} 2> ctypesgen.err
  DEPENDS ${headers}
  COMMENT "Generated python message definitions"
  VERBATIM
)
add_custom_target(lib${CMAKE_PROJECT_NAME}_py ALL DEPENDS lib${CMAKE_PROJECT_NAME}_py.py)
