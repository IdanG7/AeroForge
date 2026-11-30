# ──────────────────────────────────────────────────────────────────────────
# Tiercel-Track: Follow-mode application
# ──────────────────────────────────────────────────────────────────────────

add_executable(tiercel-track
  tiercel-track.cpp
)

target_link_libraries(tiercel-track
  PRIVATE
    tc_pipeline
    tc_perception
)

if(TIERCEL_WITH_IMGUI)
  target_link_libraries(tiercel-track PRIVATE tc_ui)
endif()

# Set output directory
set_target_properties(tiercel-track PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

# Install
install(TARGETS tiercel-track
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
