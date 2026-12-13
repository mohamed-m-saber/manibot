cmake_minimum_required(VERSION 3.8)
project(manibot_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED) # <--- ADD THIS
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(std_msgs REQUIRED)

# Install Python modules to site-packages
ament_python_install_package(semantic_segmentation) # <--- ADD THIS

install(PROGRAMS
  scripts/color_detector.py
  scripts/color_tracker_node.py
  scripts/color_tracking_command_node.py
  scripts/qr_detector.py
  scripts/qr_executor.py
  scripts/object_tracking.py
  scripts/object_detector.py
  scripts/object_following.py
  scripts/human_detector.py
  scripts/human_following.py
  scripts/finger_tip_detector.py
  scripts/finger_tip_tracker.py
  scripts/face_recognition_node.py
  human_interaction/voice_command_execution.py
  human_interaction/tts_test.py
  human_interaction/stt_test.py
  human_interaction/mic_streamer.py
  human_interaction/prompts.py
  hand_gesture_recognition/app.py
  semantic_segmentation/run_segmentation.py 
  DESTINATION lib/${PROJECT_NAME}
)

# Install hand gesture recognition directory
install(
  DIRECTORY hand_gesture_recognition/
  DESTINATION lib/${PROJECT_NAME}/hand_gesture
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.ipynb" EXCLUDE
)

install(
  DIRECTORY human_interaction/
  DESTINATION lib/${PROJECT_NAME}/human_interaction
  USE_SOURCE_PERMISSIONS
  PATTERN "stt_test.py" EXCLUDE
  PATTERN "tts_test.py" EXCLUDE
  PATTERN "mic_streamer.py" EXCLUDE
  PATTERN "voice_command_execution.py" EXCLUDE
  PATTERN "prompts.py" EXCLUDE
)

install(
  DIRECTORY include
  DESTINATION share/${PROJECT_NAME}
)

# Face recognition ONNX models must sit next to the installed node script,
# since face_recognition_node.py looks for them in its own directory by
# default at runtime.
install(FILES
  scripts/face_detection_yunet_2023mar.onnx
  scripts/face_recognition_sface_2021dec.onnx
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
