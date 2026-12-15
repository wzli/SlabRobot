set(LIBSLAB_SRCS "src/slab.c")
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include/slab_nn_weights.h")
    list(APPEND LIBSLAB_SRCS "src/slab_ai_ctrl.c")
endif()

idf_component_register(SRCS ${LIBSLAB_SRCS}
                       INCLUDE_DIRS "include")
