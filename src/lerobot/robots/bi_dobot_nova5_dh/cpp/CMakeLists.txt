cmake_minimum_required(VERSION 3.16)
project(dobot_nova5_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import pybind11; print(pybind11.get_cmake_dir())"
    OUTPUT_VARIABLE PYBIND11_CMAKE_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE PYBIND11_RESULT
)
if(NOT PYBIND11_RESULT EQUAL 0)
    message(FATAL_ERROR "pybind11 is required. Install it in the active environment.")
endif()
set(pybind11_DIR ${PYBIND11_CMAKE_DIR})
find_package(pybind11 CONFIG REQUIRED)
find_package(Threads REQUIRED)

set(DOBOT_CPP_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../TCP-IP-CR-CPP-V4/Cpp")

pybind11_add_module(dobot_nova5_cpp
    dobot_nova5_cpp.cpp
    ${DOBOT_CPP_SDK_DIR}/api/BitConverter.cpp
    ${DOBOT_CPP_SDK_DIR}/api/Dashboard.cpp
    ${DOBOT_CPP_SDK_DIR}/api/DobotClient.cpp
    ${DOBOT_CPP_SDK_DIR}/api/ErrorInfoBean.cpp
    ${DOBOT_CPP_SDK_DIR}/api/ErrorInfoHelper.cpp
    ${DOBOT_CPP_SDK_DIR}/api/Feedback.cpp
)

target_include_directories(dobot_nova5_cpp PRIVATE
    ${DOBOT_CPP_SDK_DIR}/api
)

target_link_libraries(dobot_nova5_cpp PRIVATE Threads::Threads)

set_target_properties(dobot_nova5_cpp PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/..
)
