cmake_minimum_required(VERSION 3.14)
project(RoboKinematicsCPP)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

include_directories(include)

add_executable(robo_sim 
    src/main.cpp 
    src/Kinematics6DOF.cpp 
    src/RRTStar3D.cpp
)

target_link_libraries(robo_sim Eigen3::Eigen)

cmake_minimum_required(VERSION 3.14)
project(RoboKinematicsCPP)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

include_directories(include)

add_executable(robo_sim
    src/main.cpp
    src/Kinematics6DOF.cpp
    src/RRTStar3D.cpp
)
target_link_libraries(robo_sim Eigen3::Eigen)

add_executable(robo_tests
    tests/test_kinematics_rrt.cpp
    src/Kinematics6DOF.cpp
    src/RRTStar3D.cpp
)
target_link_libraries(robo_tests Eigen3::Eigen)

