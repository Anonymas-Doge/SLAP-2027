cmake_minimum_required(VERSION 3.14)
project(layer3_locomotion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(gait_core STATIC src/gait/gait_params.cpp
                             src/gait/phase_clock.cpp
                             src/gait/stance_trajectory.cpp
                             src/gait/swing_trajectory.cpp
                             src/gait/foot_placement.cpp
                             src/gait/leg_velocity.cpp
                             src/gait/gait_generator.cpp)

add_executable(layer3_node src/main.cpp src/layer3_manager.cpp)

target_include_directories(gait_core PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(gait_core PUBLIC cxx_std_17)

target_link_libraries(
        layer3_node
        gait_core
        rclcpp::rclcpp
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
        ${std_msgs_TARGETS}
)

install(TARGETS layer3_node
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
        DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    # the following line skips the linter which checks for copyrights
    # comment the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)
    # the following line skips cpplint (only works in a git repo)
    # comment the line when this package is in a git repo and when
    # a copyright and license is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)
    # the following lines skip the ROS formatting checks (2-space indent style);
    # this package uses 4-space indentation. Remove them if the team adopts ROS style.
    set(ament_cmake_uncrustify_FOUND TRUE)
    set(ament_cmake_lint_cmake_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()

    ament_add_gtest(test_layer3 test/test_phase_clock.cpp
                                test/test_stance_trajectory.cpp
                                test/test_swing_trajectory.cpp
                                test/test_leg_velocity.cpp
                                test/test_foot_placement.cpp
                                test/test_gait_generator.cpp)
    target_link_libraries(test_layer3
                          gait_core)
endif()

ament_package()