link_libraries(spacecal_warnings)
include_directories(${CMAKE_BINARY_DIR}/generated)

add_executable(filter_tests filter_tests.cpp)
target_include_directories(filter_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common)
set_target_properties(filter_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME filter COMMAND filter_tests)

add_executable(update_tests update_tests.cpp)
target_include_directories(update_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib)
set_target_properties(update_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME update COMMAND update_tests)

add_executable(fixup_tests fixup_tests.cpp)
target_include_directories(fixup_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
set_target_properties(fixup_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME fixup COMMAND fixup_tests)

add_executable(autodetect_tests autodetect_tests.cpp)
target_include_directories(autodetect_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib)
set_target_properties(autodetect_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME autodetect COMMAND autodetect_tests)

add_executable(skeletal_tests skeletal_tests.cpp)
target_include_directories(skeletal_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
set_target_properties(skeletal_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME skeletal COMMAND skeletal_tests)

add_executable(basestations_tests basestations_tests.cpp)
target_include_directories(basestations_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/lib)
set_target_properties(basestations_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME basestations COMMAND basestations_tests)

add_executable(driverconflict_tests driverconflict_tests.cpp)
target_include_directories(driverconflict_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib)
set_target_properties(driverconflict_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME driverconflict COMMAND driverconflict_tests)

add_executable(dashboard_pointer_tests dashboard_pointer_tests.cpp)
target_include_directories(dashboard_pointer_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(dashboard_pointer_tests PRIVATE imgui)
set_target_properties(dashboard_pointer_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME dashboard_pointer COMMAND dashboard_pointer_tests)

add_executable(presentation_runtime_tests presentation_runtime_tests.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/AppWindow.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/stb_image_impl.cpp
	${CMAKE_SOURCE_DIR}/lib/imgui/backends/imgui_impl_glfw.cpp
	${CMAKE_SOURCE_DIR}/lib/imgui/backends/imgui_impl_opengl3.cpp)
target_include_directories(presentation_runtime_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(presentation_runtime_tests PRIVATE NOMINMAX UNICODE VR_API_EXPORT SPACECAL_TEST_ASSET_DIR="${CMAKE_SOURCE_DIR}/src/overlay")
target_link_libraries(presentation_runtime_tests PRIVATE imgui glfw gl3w opengl32 dwmapi)
set_target_properties(presentation_runtime_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME presentation_runtime COMMAND presentation_runtime_tests)
set_tests_properties(presentation_runtime PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
set(SPACECAL_TEST_OPENGL_DIR "" CACHE PATH "Folder with a Mesa opengl32.dll and libgallium_wgl.dll for GPU-less test runs")
if(SPACECAL_TEST_OPENGL_DIR)
	set(SPACECAL_TEST_OPENGL_FILES ${SPACECAL_TEST_OPENGL_DIR}/opengl32.dll ${SPACECAL_TEST_OPENGL_DIR}/libgallium_wgl.dll)
	foreach(opengl_file ${SPACECAL_TEST_OPENGL_FILES})
		if(NOT EXISTS ${opengl_file})
			message(FATAL_ERROR "SPACECAL_TEST_OPENGL_DIR has no ${opengl_file}")
		endif()
	endforeach()
	set_target_properties(presentation_runtime_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/software_opengl)
	add_custom_command(TARGET presentation_runtime_tests POST_BUILD
		COMMAND ${CMAKE_COMMAND} -E copy_if_different ${SPACECAL_TEST_OPENGL_FILES} $<TARGET_FILE_DIR:presentation_runtime_tests>
		VERBATIM)
	set_tests_properties(presentation_runtime PROPERTIES ENVIRONMENT "GALLIUM_DRIVER=llvmpipe;SPACECAL_EXPECT_RENDERER=llvmpipe")
endif()

add_executable(posehealth_tests posehealth_tests.cpp)
target_include_directories(posehealth_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
set_target_properties(posehealth_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME posehealth COMMAND posehealth_tests)

add_executable(posehook_tests posehook_tests.cpp)
target_include_directories(posehook_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
set_target_properties(posehook_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME posehook COMMAND posehook_tests)

add_executable(stick_tests stick_tests.cpp)
target_include_directories(stick_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common)
set_target_properties(stick_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME stick COMMAND stick_tests)

add_executable(stick_profile_tests stick_profile_tests.cpp)
target_include_directories(stick_profile_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(stick_profile_tests PRIVATE NOMINMAX)
set_target_properties(stick_profile_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME stick_profile COMMAND stick_profile_tests)

add_executable(stick_hook_tests stick_hook_tests.cpp ${CMAKE_SOURCE_DIR}/src/driver/StickHook.cpp ${CMAKE_SOURCE_DIR}/src/driver/Hooking.cpp ${CMAKE_SOURCE_DIR}/src/driver/Logging.cpp)
target_include_directories(stick_hook_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include)
target_link_libraries(stick_hook_tests PRIVATE minhook)
target_compile_definitions(stick_hook_tests PRIVATE NOMINMAX)
set_target_properties(stick_hook_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME stick_hook COMMAND stick_hook_tests)

set(PERF_DRIVER_SOURCES
	${CMAKE_SOURCE_DIR}/src/driver/ServerTrackedDeviceProvider.cpp
	${CMAKE_SOURCE_DIR}/src/driver/IPCServer.cpp
	${CMAKE_SOURCE_DIR}/src/driver/InterfaceHookInjector.cpp
	${CMAKE_SOURCE_DIR}/src/driver/SkeletalHook.cpp
	${CMAKE_SOURCE_DIR}/src/driver/StickHook.cpp
	${CMAKE_SOURCE_DIR}/src/driver/Hooking.cpp
	${CMAKE_SOURCE_DIR}/src/driver/Logging.cpp)
add_executable(perf_driver_tests perf_driver_tests.cpp ${PERF_DRIVER_SOURCES})
target_include_directories(perf_driver_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(perf_driver_tests PRIVATE minhook)
target_compile_definitions(perf_driver_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(perf_driver_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME perf_driver COMMAND perf_driver_tests)
set_tests_properties(perf_driver PROPERTIES LABELS perf RUN_SERIAL TRUE)

target_link_libraries(autodetect_tests PRIVATE calibration_replay_support)

add_executable(perf_overlay_tests perf_overlay_tests.cpp)
target_include_directories(perf_overlay_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include)
target_link_libraries(perf_overlay_tests PRIVATE minhook calibration_replay_support)
target_compile_definitions(perf_overlay_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(perf_overlay_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME perf_overlay COMMAND perf_overlay_tests)
set_tests_properties(perf_overlay PROPERTIES LABELS perf RUN_SERIAL TRUE)

add_executable(profile_tests profile_tests.cpp)
target_include_directories(profile_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(profile_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(profile_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME profile COMMAND profile_tests)

set(PERF_OVERLAY_UI_SOURCES
	${CMAKE_SOURCE_DIR}/lib/imgui/imgui.cpp
	${CMAKE_SOURCE_DIR}/lib/imgui/imgui_demo.cpp
	${CMAKE_SOURCE_DIR}/lib/imgui/imgui_draw.cpp
	${CMAKE_SOURCE_DIR}/lib/imgui/imgui_tables.cpp
	${CMAKE_SOURCE_DIR}/lib/imgui/imgui_widgets.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/MainWindow.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/Sidebar.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/Style.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/Widgets.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/UpdateUI.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/DriverConflictUI.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/PosePanel.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/AboutPage.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/BaseStationsPage.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/CalibrationPage.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/DevicePickers.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/LearnPage.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/SettingsPage.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/ui/pages/SmoothingPage.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/imgui_extensions.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/EmbeddedFontText.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/EmbeddedFontIcons.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/VRState.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/AutoDetectController.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/DriverConflictState.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/LegacyInstall.cpp
	${CMAKE_SOURCE_DIR}/src/overlay/Updater.cpp)
add_executable(perf_overlay_ui_tests perf_overlay_ui_tests.cpp ${PERF_OVERLAY_UI_SOURCES})
target_include_directories(perf_overlay_ui_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/imgui ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include)
target_link_libraries(perf_overlay_ui_tests PRIVATE minhook shell32 ole32 winhttp crypt32 calibration_replay_support)
target_compile_definitions(perf_overlay_ui_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS IMGUI_DEFINE_MATH_OPERATORS IMGUI_ENABLE_TEST_ENGINE VR_API_EXPORT)
if(MSVC)
	target_compile_options(perf_overlay_ui_tests PRIVATE /bigobj)
else()
	target_compile_options(perf_overlay_ui_tests PRIVATE -Wa,-mbig-obj)
endif()
set_target_properties(perf_overlay_ui_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME perf_overlay_ui COMMAND perf_overlay_ui_tests)
set_tests_properties(perf_overlay_ui PROPERTIES LABELS perf RUN_SERIAL TRUE)

add_executable(scripts_tests scripts_tests.cpp)
target_include_directories(scripts_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib)
set_target_properties(scripts_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME scripts COMMAND scripts_tests)

add_executable(driver_race_tests driver_race_tests.cpp ${PERF_DRIVER_SOURCES})
target_include_directories(driver_race_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(driver_race_tests PRIVATE minhook)
target_compile_definitions(driver_race_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(driver_race_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME driver_race COMMAND driver_race_tests)
set_tests_properties(driver_race PROPERTIES LABELS perf RUN_SERIAL TRUE)

add_executable(protocol_tests protocol_tests.cpp protocol_tests_driverside.cpp)
target_include_directories(protocol_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(protocol_tests PRIVATE NOMINMAX)
set_target_properties(protocol_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME protocol COMMAND protocol_tests)

add_executable(math_tests math_tests.cpp)
target_include_directories(math_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_link_libraries(math_tests PRIVATE calibration_replay_support)
target_compile_definitions(math_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(math_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME math COMMAND math_tests)

add_executable(solver_tests solver_tests.cpp)
target_include_directories(solver_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_link_libraries(solver_tests PRIVATE calibration_replay_support)
target_compile_definitions(solver_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(solver_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME solver COMMAND solver_tests)

add_executable(joint_solver_tests joint_solver_tests.cpp)
target_include_directories(joint_solver_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_link_libraries(joint_solver_tests PRIVATE calibration_replay_support)
target_compile_definitions(joint_solver_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(joint_solver_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME joint_solver COMMAND joint_solver_tests)

add_executable(joint_filter_tests joint_filter_tests.cpp)
target_include_directories(joint_filter_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_link_libraries(joint_filter_tests PRIVATE calibration_replay_support)
target_compile_definitions(joint_filter_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(joint_filter_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME joint_filter COMMAND joint_filter_tests)

add_executable(headlock_filter_tests headlock_filter_tests.cpp)
target_include_directories(headlock_filter_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common)
target_compile_definitions(headlock_filter_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(headlock_filter_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME headlock_filter COMMAND headlock_filter_tests)

foreach(replay_target calibration_replay_tests calibration_replay_tool headlock_guard_tests)
	add_executable(${replay_target} ${replay_target}.cpp)
	target_link_libraries(${replay_target} PRIVATE calibration_replay_support)
	set_target_properties(${replay_target} PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
endforeach()
target_compile_definitions(calibration_replay_tests PRIVATE SPACECAL_TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
add_test(NAME calibration_replay COMMAND calibration_replay_tests)
add_test(NAME headlock_guard COMMAND headlock_guard_tests)

add_executable(perf_overlay_config_tests perf_overlay_config_tests.cpp)
target_include_directories(perf_overlay_config_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include)
target_link_libraries(perf_overlay_config_tests PRIVATE minhook)
target_compile_definitions(perf_overlay_config_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(perf_overlay_config_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME perf_overlay_config COMMAND perf_overlay_config_tests)
set_tests_properties(perf_overlay_config PROPERTIES LABELS perf RUN_SERIAL TRUE)

add_executable(blend_tests blend_tests.cpp ${PERF_DRIVER_SOURCES})
target_include_directories(blend_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(blend_tests PRIVATE minhook)
target_compile_definitions(blend_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(blend_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME blend COMMAND blend_tests)

add_executable(smoothing_pose_tests smoothing_pose_tests.cpp ${PERF_DRIVER_SOURCES})
target_include_directories(smoothing_pose_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(smoothing_pose_tests PRIVATE minhook)
target_compile_definitions(smoothing_pose_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(smoothing_pose_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME smoothing_pose COMMAND smoothing_pose_tests)

add_executable(headlock_driver_tests headlock_driver_tests.cpp ${PERF_DRIVER_SOURCES})
target_include_directories(headlock_driver_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers ${CMAKE_SOURCE_DIR}/lib/minhook/include ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(headlock_driver_tests PRIVATE minhook)
target_compile_definitions(headlock_driver_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(headlock_driver_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME headlock_driver COMMAND headlock_driver_tests)

add_executable(utf8_acp_tests utf8_acp_tests.cpp ${CMAKE_SOURCE_DIR}/src/overlay/spacecal.manifest)
target_compile_definitions(utf8_acp_tests PRIVATE NOMINMAX UNICODE)
set_target_properties(utf8_acp_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME utf8_acp COMMAND utf8_acp_tests)
add_test(NAME utf8_acp_overlay COMMAND utf8_acp_tests $<TARGET_FILE:SpaceCalibratorOverlay>)
set_tests_properties(utf8_acp_overlay PROPERTIES SKIP_RETURN_CODE 77)

add_executable(keyboard_text_tests keyboard_text_tests.cpp)
target_include_directories(keyboard_text_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/lib)
target_link_libraries(keyboard_text_tests PRIVATE imgui)
set_target_properties(keyboard_text_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME keyboard_text COMMAND keyboard_text_tests)

add_executable(driver_unload_tests driver_unload_tests.cpp)
target_include_directories(driver_unload_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(driver_unload_tests PRIVATE NOMINMAX UNICODE)
set_target_properties(driver_unload_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_dependencies(driver_unload_tests SpaceCalibratorDriver)
add_test(NAME driver_unload COMMAND driver_unload_tests $<TARGET_FILE:SpaceCalibratorDriver> WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})

add_executable(driver_compat_tests driver_compat_tests.cpp driver_hook_isolation_tests.cpp
	${CMAKE_SOURCE_DIR}/src/driver/Hooking.cpp ${CMAKE_SOURCE_DIR}/src/driver/Logging.cpp)
target_include_directories(driver_compat_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(driver_compat_tests PRIVATE NOMINMAX UNICODE)
set_target_properties(driver_compat_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_dependencies(driver_compat_tests SpaceCalibratorDriver)
add_test(NAME driver_compat COMMAND driver_compat_tests $<TARGET_FILE:SpaceCalibratorDriver> WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(driver_compat driver_unload PROPERTIES RUN_SERIAL TRUE)
set_tests_properties(driver_compat PROPERTIES TIMEOUT 20)

foreach(build_id_target perf_driver_tests driver_race_tests blend_tests smoothing_pose_tests headlock_driver_tests perf_overlay_ui_tests)
	add_dependencies(${build_id_target} spacecal_build_id)
endforeach()

add_executable(headlock_overlay_tests headlock_overlay_tests.cpp)
target_include_directories(headlock_overlay_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/src/driver ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_link_libraries(headlock_overlay_tests PRIVATE calibration_replay_support)
target_compile_definitions(headlock_overlay_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(headlock_overlay_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME headlock_overlay COMMAND headlock_overlay_tests)

add_executable(headlock_status_tests headlock_status_tests.cpp)
target_include_directories(headlock_status_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay ${CMAKE_SOURCE_DIR}/src/common ${CMAKE_SOURCE_DIR}/lib ${CMAKE_SOURCE_DIR}/lib/openvr/headers)
target_compile_definitions(headlock_status_tests PRIVATE NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
set_target_properties(headlock_status_tests PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON FOLDER "tests")
add_test(NAME headlock_status COMMAND headlock_status_tests)
