add_library(sensor-pcl SHARED
	Common.cpp
	PointCloudSensor.cpp
	PointCloudReference.cpp
)

target_include_directories(sensor-pcl
	PUBLIC
		$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
		$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
		${PCL_INCLUDE_DIRS}
)

if(TARGET pclomp::registration)
	set(SLAM3D_REGISTRATION pclomp::registration)
	target_compile_definitions(sensor-pcl PRIVATE USE_PCLOMP)
	# also use openmp for slam3d
	target_compile_options(sensor-pcl PRIVATE -fopenmp)
else()
	set(SLAM3D_REGISTRATION ${PCL_REGISTRATION_LIBRARIES})
endif()

target_link_libraries(sensor-pcl
	PUBLIC
		core
	PRIVATE
		Boost::serialization
		${SLAM3D_REGISTRATION}
		${PCL_SAMPLE_CONCENSUS_LIBRARIES}
		${PCL_IO_LIBRARIES}
)

# Install header files
install(DIRECTORY ./
	DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/slam3d/sensor/pcl
	FILES_MATCHING PATTERN "*.hpp"
)

# Install the binaries
install(TARGETS sensor-pcl EXPORT slam3d-targets
	ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
	LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

# Install pkg-config file
# Before version 1.14 pkg-config files of PCL had a version suffix.
IF("${PCL_VERSION_MAJOR}.${PCL_VERSION_MINOR}" VERSION_LESS 1.14)
    SET(PCL_VERSION_SUFFIX "-${PCL_VERSION_MAJOR}.${PCL_VERSION_MINOR}")
ENDIF()
configure_file(slam3d_sensor_pcl.pc.in slam3d_sensor_pcl.pc @ONLY)
install(
	FILES ${PROJECT_BINARY_DIR}/slam3d/sensor/pcl/slam3d_sensor_pcl.pc
	DESTINATION lib/pkgconfig
)

set_target_properties(sensor-pcl PROPERTIES
	OUTPUT_NAME slam3d_sensor_pcl
)

# Build test
add_executable(pcl_sensor_test PointCloudSensorTest.cpp)

target_link_libraries(pcl_sensor_test
	Boost::unit_test_framework
	${PCL_IO_LIBRARIES}
	sensor-pcl
	graph-boost
)

target_compile_definitions(pcl_sensor_test
	PRIVATE
		BOOST_TEST_DYN_LINK
		TEST_FILE_PATH="${PROJECT_SOURCE_DIR}/test"
)

add_test(pcl_sensor pcl_sensor_test)

add_executable(registration_logging_test RegistrationLoggingTest.cpp)

target_link_libraries(registration_logging_test
	Boost::unit_test_framework
	sensor-pcl
	graph-boost
)

target_compile_definitions(registration_logging_test PRIVATE BOOST_TEST_DYN_LINK)

add_test(registration_logging registration_logging_test)
