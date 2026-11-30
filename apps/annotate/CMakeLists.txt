# ──────────────────────────────────────────────────────────────────────────
# AeroForge-Annotate: ground-truth box annotation for recorded clips
# ──────────────────────────────────────────────────────────────────────────

# The tool is a GUI: nothing to build without ImGui/GLFW.
if(AEROFORGE_WITH_IMGUI)
  add_executable(aeroforge-annotate
    aeroforge-annotate.cpp
  )

  # af_ui: the HUD window (ImGui + GLFW + OpenGL), which carries af_core publicly
  # af_core: af::load_recording, af::load_ground_truth, OpenCV (videoio, imgproc)
  target_link_libraries(aeroforge-annotate
    PRIVATE
      af_ui
      af_core
  )

  set_target_properties(aeroforge-annotate PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
  )

  install(TARGETS aeroforge-annotate
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
endif()
