cmake_minimum_required(VERSION 3.0.0)
project(RAMS VERSION 0.1.0)

# set(CMAKE_C_COMPILER arm-linux-gnueabihf-gcc)
#set(CMAKE_CXX_COMPILER arm-linux-gnueabihf-g++)
set(CMAKE_C_COMPILER "/usr/bin/arm-linux-gnueabihf-gcc")
set(CMAKE_CXX_COMPILER "/usr/bin/arm-linux-gnueabihf-g++")


# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv6 -mfpu=vfp")
# add_compile_options( -with-arch=armv6 -with-float=hard -with-fpu=vfp )
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14")
set(CMAKE_CXX_STANDARD 11)

# set(CMAKE_CXX_FLAGS " -march=armv6 -mfpu=vfp")
# set(CMAKE_C_FLAGS " -march=armv6 -mfpu=vfp")
# set(CMAKE_BUILD_TYPE "Debug")
set(CMAKE_BUILD_TYPE "Release")
message(STATUS "CMAKE_BUILD_TYPE: " ${CMAKE_BUILD_TYPE})
################################################################################
#PACKAGES
find_package(Threads REQUIRED)
# find_package(Eigen3)

# find_library(WIRINGPI_LIBRARIES NAMES wiringPi)

include(CTest)
enable_testing()

################################################################################
#INCLUDES
set(MAVKIT_HEADERS_DIR include/mavkit/)
set(MSG_HEADERS_DIR include/msg/)
set(RAMS_HEADERS_DIR include/rams/)
set(EIGEN3_INCLUDE_DIR include/eigen)
set(WIRINGPI_LIBRARIES ${CMAKE_SOURCE_DIR}/lib/libwiringPi.so)
set(WIRINGPI_INCLUDE_DIR include/wiringPi/)

# find_library(WIRINGPI_LIBRARIES NAMES wiringPi)  ${CMAKE_SOURCE_DIR}/

message(STATUS "EIGEN3_INCLUDE_DIR: " ${EIGEN3_INCLUDE_DIR})
message(STATUS "WIRINGPI_LIBRARIES: " ${WIRINGPI_LIBRARIES})
message(STATUS "CMAKE_THREAD_LIBS_INIT: " ${PROJECT_PATH})

include_directories(
    include
    include/nlohmann
    ${EIGEN3_INCLUDE_DIR}
	${MSG_HEADERS_DIR}
    ${RAMS_HEADERS_DIR}
    ${WIRINGPI_INCLUDE_DIR}
    
)
################################################################################
#LINK
# link_directories(${WIRINGPI_LIBRARIES})
LIST(APPEND LINK_LIBS
    -lpthread
    #-lcrypt
    # -lwiringPi
    # ${CMAKE_THREAD_LIBS_INIT}
)
################################################################################
#EXECUTABLE
file(GLOB_RECURSE MAVKIT_SRC "src/mavkit/*.cpp")
file(GLOB_RECURSE ACC_SRC "src/*.cpp")
file(GLOB_RECURSE RAMS_SRC "src/rams/*.cpp")

add_executable(RAMS main.cpp ${MAVKIT_SRC} ${ACC_SRC} ${RAMS_SRC})
#target_link_libraries(${PROJECT_NAME} ${WIRINGPI_LIBRARIES} ${LINK_LIBS}  ) 
#target_link_libraries(RAMS /usr/lib/x86_64-linux-gnu/libcrypt.so.1 ${WIRINGPI_LIBRARIES} ${LINK_LIBS})
#target_link_libraries(RAMS /usr/lib/x86_64-linux-gnu/libcrypt.so ${WIRINGPI_LIBRARIES} ${LINK_LIBS})
target_link_libraries(RAMS ${WIRINGPI_LIBRARIES} ${LINK_LIBS} -Wl,-rpath-link,/usr/lib/x86_64-linux-gnu)
target_link_libraries(RAMS ${WIRINGPI_LIBRARIES} ${LINK_LIBS} ${CMAKE_SOURCE_DIR}/lib/libcrypt.so)

set(CPACK_PROJECT_NAME ${PROJECT_NAME})
set(CPACK_PROJECT_VERSION ${PROJECT_VERSION})
include(CPack)
