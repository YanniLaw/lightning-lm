include(${PROJECT_SOURCE_DIR}/cmake/ui_build.cmake)
lightning_get_ui_sources(LIGHTNING_UI_SOURCES "${LIGHTNING_WITH_PANGOLIN}")

include_directories(${PROJECT_SOURCE_DIR}/src/core/miao)
add_subdirectory(core/miao)

add_library(std_descriptor STATIC
        ${PROJECT_SOURCE_DIR}/src/core/descriptor/std/STDesc.cpp
)
target_link_libraries(std_descriptor ${PCL_LIBRARIES} Eigen3::Eigen)

add_library(scan_context STATIC
        ${PROJECT_SOURCE_DIR}/src/core/descriptor/scan_context/Scancontext.cpp
)
set_target_properties(scan_context PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(scan_context PUBLIC ${PROJECT_SOURCE_DIR}/src/core/descriptor/scan_context)
target_link_libraries(scan_context ${PCL_LIBRARIES} Eigen3::Eigen)

add_library(common SHARED
        common/nav_state.cc
        common/options.cc
)

target_link_libraries(common
        ${LIGHTNING_BASE_LIBS}
)

add_library(ui SHARED
        ${LIGHTNING_UI_SOURCES}
)

target_link_libraries(ui
        common
        ${LIGHTNING_BASE_LIBS}
)

add_library(core SHARED
        common/constant.h
        common/params.cc

        io/yaml_io.cc
        io/wheel_odometry_options.cc
        io/file_io.cc

        core/lio/lio_result_conversion.cc
        core/lio/lio_factory.cc
        core/lio/keyframe_selector.cc
        core/lio/scan_accumulator.cc
        core/lio/aa-fasterlio/eskf.cc
        core/lio/aa-fasterlio/zero_velocity_updater.cc
        core/lio/aa-fasterlio/deskew_trajectory.cc
        core/lio/aa-fasterlio/imu_processing.cc
        core/lio/aa-fasterlio/laser_mapping.cc
        core/pose_graph/keyframe_collection.cc
        core/loop_closing/loop_closing.cc
        core/descriptor/descriptor_factory.cc
        core/descriptor/std_descriptor.cc
        core/descriptor/scan_context_descriptor.cc
        core/optimization/gtsam_factors.cc
        core/optimization/gtsam_optimizer.cc
        core/optimization/miao_optimizer.cc
        core/optimization/optimizer_factory.cc
        core/pose_graph/pose_graph.cc

        core/g2p5/g2p5_map.cc
        core/g2p5/g2p5.cc
        core/g2p5/g2p5_subgrid.cc

        core/maps/tiled_map.cc
        core/maps/tiled_map_chunk.cc
        core/maps/keyframe_map.cc

        core/localization/localization_result.cc
        core/localization/lidar_loc/lidar_loc.cc
        core/localization/lidar_loc/pclomp/ndt_omp.cpp
        core/localization/lidar_loc/pclomp/voxel_grid_covariance_omp.cpp

        core/localization/pose_graph/pgo.cc
        core/localization/pose_graph/pgo_impl.cc
        core/localization/pose_graph/pose_extrapolator.cc
        core/localization/localization.cpp

        utils/timer.cc
        utils/pointcloud_utils.cc
        utils/task.cc
        utils/thread_pool.cc

        core/system/slam.cc
        core/system/loc_system.cc
        core/system/sensor_dispatcher.cc
)

target_link_libraries(core
        ${LIGHTNING_BASE_LIBS}
        std_descriptor
        scan_context
        common
        miao.core
        miao.utils
        gtsam
)

if (LIGHTNING_WITH_ROS)
    add_library(ros_bridge SHARED
            core/lio/pointcloud_preprocess.cc
            ros/sensor_bridge.cc
            ros/ros_conversions.cc
            ros/slam_pose_publisher.cc
            ros/ros_visualization.cc
            ros/ros_localization_visualization.cc
            ros/slam_node.cc
            ros/localization_node.cc
            wrapper/bag_io.cc
    )

    ament_target_dependencies(
            ros_bridge
            "rclcpp"
            "std_msgs"
            "geometry_msgs"
            "sensor_msgs"
            "nav_msgs"
            "visualization_msgs"
            "std_srvs"
            "message_filters"
            "pcl_conversions"
            "tf2_ros"
            "tf2_msgs"
            "tf2"
            "rosbag2_cpp"
    )

    add_dependencies(ros_bridge
            livox_interfaces2__rosidl_typesupport_cpp
            ${PROJECT_NAME}__rosidl_typesupport_cpp
    )

    target_link_libraries(ros_bridge
            core
            ui
            ${third_party_libs}
            livox_interfaces2__rosidl_typesupport_cpp
            ${PROJECT_NAME}__rosidl_typesupport_cpp
    )

    # Compatibility target for users that still link the old monolithic name.
    add_library(${PROJECT_NAME}.libs INTERFACE)
    target_link_libraries(${PROJECT_NAME}.libs INTERFACE core ros_bridge ui)
else ()
    add_library(${PROJECT_NAME}.libs INTERFACE)
    target_link_libraries(${PROJECT_NAME}.libs INTERFACE core ui)
endif ()

install(TARGETS common core ui miao.core miao.utils
        DESTINATION lib)

if (LIGHTNING_WITH_ROS)
    install(TARGETS ros_bridge
            DESTINATION lib)
endif ()

add_subdirectory(app)
