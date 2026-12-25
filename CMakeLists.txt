cmake_minimum_required(VERSION 3.7)
project(Filters)

include(filters.cmake)

add_definitions(-fpic)

SET(DXF_SRC
        ${CMAKE_CURRENT_SOURCE_DIR}/dec_dxf.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dxf_read.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dxf_walk.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dxf_proxy.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dxf_text.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dxf_draw.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dxf_font.c
)

# stb_truetype is a single file, in include/.
SET(DXF_LIBS)

SET(DXF_INC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/dxf_font.c PROPERTIES
        OBJECT_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/fonts/sans.ttf;${CMAKE_CURRENT_SOURCE_DIR}/fonts/sans-bold.ttf;${CMAKE_CURRENT_SOURCE_DIR}/fonts/serif.ttf;${CMAKE_CURRENT_SOURCE_DIR}/fonts/mono.ttf")

add_filter(dxf
        "${DXF_SRC}"
        "${DXF_LIBS}"
        []
        ""
        "${DXF_INC}"
        ""
        "1")
