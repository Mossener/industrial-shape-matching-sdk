cmake_minimum_required(VERSION 3.20)
project(IndustrialShapeNative VERSION 0.1.0 LANGUAGES C CXX)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

add_library(industrial_shape_native SHARED src/entry.cpp)
add_library(IndustrialShapeNative::industrial_shape_native ALIAS industrial_shape_native)
target_compile_features(industrial_shape_native PRIVATE cxx_std_17)
target_compile_definitions(industrial_shape_native PRIVATE INDUSTRIAL_SHAPE_NATIVE_BUILD)
target_include_directories(industrial_shape_native PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
set_target_properties(industrial_shape_native PROPERTIES
    PREFIX "" CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
if(MSVC)
    target_compile_options(industrial_shape_native PRIVATE /W4)
else()
    target_compile_options(industrial_shape_native PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(BUILD_TESTING)
    find_package(Threads REQUIRED)
    add_executable(native_contract_tests tests/contract_tests.cpp)
    target_compile_features(native_contract_tests PRIVATE cxx_std_17)
    target_link_libraries(native_contract_tests PRIVATE industrial_shape_native Threads::Threads)
    add_test(NAME native_contract COMMAND native_contract_tests)

    add_executable(native_c_consumer tests/c_consumer.c)
    target_compile_features(native_c_consumer PRIVATE c_std_99)
    target_link_libraries(native_c_consumer PRIVATE industrial_shape_native)
    add_test(NAME native_c_abi COMMAND native_c_consumer)
endif()

install(TARGETS industrial_shape_native EXPORT IndustrialShapeNativeTargets
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES include/industrial_shape_native.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT IndustrialShapeNativeTargets NAMESPACE IndustrialShapeNative::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/IndustrialShapeNative)
configure_package_config_file(cmake/IndustrialShapeNativeConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/IndustrialShapeNativeConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/IndustrialShapeNative)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/IndustrialShapeNativeConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/IndustrialShapeNativeConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/IndustrialShapeNativeConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/IndustrialShapeNative)
