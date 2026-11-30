# ──────────────────────────────────────────────────────────────────────────
# Tiercel-Annotate: ground-truth box annotation for recorded clips
# ──────────────────────────────────────────────────────────────────────────

# The tool is a GUI: nothing to build without ImGui/GLFW.
if(TIERCEL_WITH_IMGUI)
  add_executable(tiercel-annotate
    tiercel-annotate.cpp
  )

  # tc_ui: the HUD window (ImGui + GLFW + OpenGL), which carries tc_core publicly
  # tc_core: tc::load_recording, tc::load_ground_truth, OpenCV (videoio, imgproc)
  target_link_libraries(tiercel-annotate
    PRIVATE
      tc_ui
      tc_core
  )

  set_target_properties(tiercel-annotate PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
  )

  install(TARGETS tiercel-annotate
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
endif()
