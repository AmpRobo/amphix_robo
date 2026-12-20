cmake_minimum_required(VERSION 3.8)
project(asr_sdm)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Visual meshes: each cad/<stem>.stp is tessellated at build time by tools/step2obj.py
# into meshes/<stem>.obj, <stem>.mtl and the colour texture <stem>.png (the STEP part
# colours), installed to share/asr_sdm/meshes. They are not kept in the source tree.
# <stem> must be the mesh name the URDF uses; cad/frames.txt places STEP models that are
# not in their link frame, and cad/hidden_parts.txt lists parts hidden inside a model,
# left out of its mesh.
file(GLOB ASR_SDM_STEPS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cad/*.stp")
set(ASR_SDM_FRAMES "${CMAKE_CURRENT_SOURCE_DIR}/cad/frames.txt")
set(ASR_SDM_HIDDEN "${CMAKE_CURRENT_SOURCE_DIR}/cad/hidden_parts.txt")
set(ASR_SDM_STEP2OBJ "${CMAKE_CURRENT_SOURCE_DIR}/tools/step2obj.py")
set(ASR_SDM_MESH_DIR "${CMAKE_CURRENT_BINARY_DIR}/meshes")

set(ASR_SDM_GMSH_PYTHON "${Python3_EXECUTABLE}" CACHE FILEPATH
    "Python interpreter with the gmsh and numpy modules, for tools/step2obj.py")
execute_process(COMMAND "${ASR_SDM_GMSH_PYTHON}" -c "import gmsh, numpy"
                RESULT_VARIABLE ASR_SDM_GMSH_FOUND OUTPUT_QUIET ERROR_QUIET)
if(NOT ASR_SDM_GMSH_FOUND EQUAL 0)
  message(FATAL_ERROR "${ASR_SDM_GMSH_PYTHON} cannot import gmsh and numpy, needed to "
          "tessellate cad/*.stp. Install them (sudo apt install python3-gmsh python3-numpy) "
          "or pass -DASR_SDM_GMSH_PYTHON=<python that has them>.")
endif()

set(ASR_SDM_MESHES "")
foreach(step ${ASR_SDM_STEPS})
  get_filename_component(stem "${step}" NAME_WE)
  set(outs
    "${ASR_SDM_MESH_DIR}/${stem}.obj"
    "${ASR_SDM_MESH_DIR}/${stem}.mtl"
    "${ASR_SDM_MESH_DIR}/${stem}.png")
  add_custom_command(
    OUTPUT ${outs}
    COMMAND ${CMAKE_COMMAND} -E make_directory "${ASR_SDM_MESH_DIR}"
    COMMAND "${ASR_SDM_GMSH_PYTHON}" "${ASR_SDM_STEP2OBJ}" "${step}" "${ASR_SDM_MESH_DIR}"
            --frames "${ASR_SDM_FRAMES}" --hidden "${ASR_SDM_HIDDEN}"
    DEPENDS "${step}" "${ASR_SDM_STEP2OBJ}" "${ASR_SDM_FRAMES}" "${ASR_SDM_HIDDEN}"
    COMMENT "Tessellating ${stem}.stp into a textured OBJ"
    VERBATIM
  )
  list(APPEND ASR_SDM_MESHES ${outs})
endforeach()
add_custom_target(asr_sdm_meshes ALL DEPENDS ${ASR_SDM_MESHES})

set(GENERATED_URDF_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(GENERATED_URDF "${GENERATED_URDF_DIR}/asr_sdm_segments_4.urdf")
file(MAKE_DIRECTORY "${GENERATED_URDF_DIR}")

xacro_add_xacro_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/urdf/asr_sdm_wrapper.urdf.xacro"
  "${GENERATED_URDF}"
)
add_custom_target(generate_asr_sdm_segments_4_urdf ALL
  DEPENDS "${GENERATED_URDF}"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  # 模型资产的上游版权信息仍需确认，暂不执行版权头检查。
  set(ament_cmake_copyright_FOUND TRUE)
  # 本包不包含 C/C++ 源码，跳过 cpplint。
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY config launch rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)
install(FILES ${ASR_SDM_MESHES}
  DESTINATION share/${PROJECT_NAME}/meshes
)
install(FILES "${GENERATED_URDF}"
  DESTINATION share/${PROJECT_NAME}/urdf/generated
)
install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
