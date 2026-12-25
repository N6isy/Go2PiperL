cmake_minimum_required(VERSION 3.16)
project(go2_rl_deploy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG -Wall")

set(TP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../third_party")
include_directories(BEFORE
  "${TP_DIR}/include"
  "${TP_DIR}/thirdparty_include"
  "${TP_DIR}/thirdparty_include/ddscxx"
  "/usr/include/eigen3"
)

find_package(Threads REQUIRED)

set(UNITREE_LIBS
  "${TP_DIR}/lib/libunitree_sdk2.a"
  "${TP_DIR}/lib/libddscxx.so"
  "${TP_DIR}/lib/libddsc.so"
  yaml-cpp
  Threads::Threads
  dl
  rt
)

set(CMAKE_BUILD_RPATH "$ORIGIN/../third_party/lib")
set(CMAKE_INSTALL_RPATH "$ORIGIN/../third_party/lib")

add_executable(go2_rl_ctrl src/go2_rl_ctrl.cpp)
target_link_libraries(go2_rl_ctrl PRIVATE ${UNITREE_LIBS})

add_executable(go2_mode_switch src/go2_mode_switch.cpp)
target_link_libraries(go2_mode_switch PRIVATE ${UNITREE_LIBS})
