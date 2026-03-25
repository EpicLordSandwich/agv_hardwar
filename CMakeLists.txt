cmake_minimum_required(VERSION 3.8)
project(agv_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Nájdenie závislostí
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Pouitie PkgConfig pre libserial, keïe chýba CMake modul
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSERIAL REQUIRED libserial)

# 2. Vytvorenie kninice
add_library(agv_hardware SHARED
  src/diffbot_system.cpp
)

# 3. Povedz kompilátoru, kde sú .hpp hlavièky
target_include_directories(agv_hardware PRIVATE
  include
  ${LIBSERIAL_INCLUDE_DIRS}
)

# 4. Prepojenie s kninicami
target_link_libraries(agv_hardware
  PUBLIC
  hardware_interface::hardware_interface
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${LIBSERIAL_LIBRARIES}
)

# 5. Exportovanie pluginu
pluginlib_export_plugin_description_file(hardware_interface agv_hardware.xml)

# 6. Intalácia súborov
install(TARGETS agv_hardware
  DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
