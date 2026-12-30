add_library(grblhal-interlock INTERFACE)
target_sources(grblhal-interlock INTERFACE ${CMAKE_CURRENT_LIST_DIR}/spindle_interlock.c)
target_include_directories(grblhal-interlock INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_link_options(grblhal-interlock INTERFACE -Wl,--wrap=ioport_digital_out)
