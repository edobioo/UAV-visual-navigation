cmake_minimum_required(VERSION 3.16)
project(visualnav LANGUAGES CXX)

find_package(OpenCV REQUIRED COMPONENTS core imgcodecs highgui imgproc)
find_package(GDAL CONFIG REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

file(GLOB_RECURSE VISUALNAV_SOURCES CONFIGURE_DEPENDS "src/*.cpp")
add_executable(runmain ${VISUALNAV_SOURCES})
target_compile_features(runmain PRIVATE cxx_std_17)
target_include_directories(runmain PRIVATE include)
target_link_libraries(runmain PRIVATE ${OpenCV_LIBS})
target_link_libraries(runmain PRIVATE GDAL::GDAL)
target_link_libraries(runmain PRIVATE Eigen3::Eigen)
