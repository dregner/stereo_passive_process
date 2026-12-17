#include "passive_stereo_capture/pipeline/passive_stereo_node.hpp"

namespace passive_stereo_capture
{

void PassiveStereoNode::declareParameters()
{
    // Camera
    declare_parameter("acquisition_mode", std::string("legacy"));
    declare_parameter("raw_pixel_format", std::string("BayerRG12p"));
    declare_parameter("cam_left_serial", "23267852");
    declare_parameter("cam_right_serial", "23267854");
    declare_parameter("frame_rate", 30.0);
    declare_parameter("exposure_time", 33333.84);
    declare_parameter("gain", 0.0);
    declare_parameter("gain_auto", false);
    declare_parameter("balance_white_auto", true);
    declare_parameter("color_correction_enabled", false);
    declare_parameter("color_output_transfer", std::string("auto")); // auto | linear | srgb
    declare_parameter("color_profile_left", std::string(""));
    declare_parameter("color_profile_right", std::string(""));
    declare_parameter("color_correction_backend", std::string("spinnaker"));
    declare_parameter("color_ccm_left", std::vector<double>{1, 0, 0, 0, 1, 0, 0, 0, 1});
    declare_parameter("color_ccm_right", std::vector<double>{1, 0, 0, 0, 1, 0, 0, 0, 1});
    declare_parameter("binning", 1);
    declare_parameter("trigger_mode", false);
    declare_parameter("trigger_delay_us", 29);
    declare_parameter("trigger_source", std::string("Line3"));
    declare_parameter("trigger_activation", std::string("RisingEdge"));
    declare_parameter("trigger_generator", std::string("gpio")); // gpio | pwm | external
    declare_parameter("pwm_chip", std::string("/sys/class/pwm/pwmchip2"));
    declare_parameter("pwm_channel", 0);
    declare_parameter("pwm_duty_cycle_percent", 50.0);
    declare_parameter("max_consec_errors", 10);
    declare_parameter("sync_tolerance_ms", 0.0);

    // GPIO
    declare_parameter("gpio_chip", std::string("gpiochip0"));
    declare_parameter("gpio_line", (int)85); // PN.01 = GPIO27 = trigger line

    // Calibration
    declare_parameter("calibration_file", std::string(""));

    // CLAHE
    declare_parameter("clahe_clip_limit", 2.0);
    declare_parameter("clahe_tile_size", 8);
    declare_parameter("shadow_preview_profile", std::string(""));
    declare_parameter("enable_clahe", false);

    // SLAM
    declare_parameter("slam_enabled", true);
    declare_parameter("slam_enable_clahe", true);
    declare_parameter("slam_voc_file", std::string(""));
    declare_parameter("slam_settings_file", std::string(""));
    declare_parameter("slam_scale_factor", 1.0);
    declare_parameter("slam_enu_publish", true);
    declare_parameter("slam_tf_publish", false);
    declare_parameter("slam_cloud_hz", 2.0);
    declare_parameter("slam_path_hz", 2.0);
    declare_parameter("slam_publish_tracked_image", false);
    declare_parameter("slam_tracked_image_hz", 10.0);
    declare_parameter("frame_id", std::string("map"));
    declare_parameter("parent_frame_id", std::string("base_link"));
    declare_parameter("child_frame_id", std::string("Passive/left_camera_link"));

    // Disparity
    declare_parameter("disparity_backend", std::string("retinify"));
    declare_parameter("color_conversion_backend", std::string("cuda"));
    declare_parameter("disparity_enabled", true);
    declare_parameter("disp_publish_cloud", false);
    declare_parameter("depth_mode", std::string("accurate"));
    declare_parameter("max_dist", 15.0);
    declare_parameter("sampling_factor", 1.0);
    declare_parameter("crop_factor", 1.0);
    declare_parameter("min_confidence", 0.35);
    declare_parameter("confidence_radius", 2);
    declare_parameter("confidence_alpha", 2.0);
    declare_parameter("publish_confidence", true);
    declare_parameter("disp_frame_id", std::string("Passive/left_camera_link"));
    declare_parameter("depth_process_hz", 10.0);
    declare_parameter("disparity_nice", 5);
    declare_parameter("slam_trace_path", std::string(""));
    declare_parameter("disparity_trace_path", std::string(""));
    declare_parameter("opencv_threads", 0);
    declare_parameter("disp_cloud_hz", 3.0);
    declare_parameter("disp_cloud_max_points", 40000);
    declare_parameter("depth_width", 0);
    declare_parameter("depth_height", 0);
    declare_parameter("disp_image_hz", 10.0);

    // MAVLink: opening a connection is opt-in, independent of preview/depth.
    declare_parameter("mavlink_enabled", false);
    declare_parameter("mavlink_bridge_url", std::string("udp://:14555@127.0.0.1:14550"));
    declare_parameter("mavlink_message", std::string("estimate"));
    declare_parameter("mavlink_system_id", 1);
    declare_parameter("mavlink_component_id", 197);
    declare_parameter("mavlink_max_gap_sec", 0.5);
    declare_parameter("mavlink_map_yaw_deg", 0.0);
    declare_parameter("mavlink_position_variance", 0.05);
    declare_parameter("mavlink_angle_variance", 0.1);
    declare_parameter("mavlink_confidence", 100.0);
    declare_parameter("slam_ekf_alignment", false);
    declare_parameter("mavlink_autopilot_system_id", 1);
    declare_parameter("mavlink_ekf_max_skew_sec", 0.15);

    // Preview
    declare_parameter("preview_enabled", true);
    declare_parameter("preview_width", 612);
    declare_parameter("preview_height", 512);
    declare_parameter("preview_quality", 50);
    declare_parameter("preview_fps", 10.0);

    declare_parameter("raw_image_output_dir", std::string("data"));
    declare_parameter("record_raw_enabled", false);
    declare_parameter("record_queue_capacity", 16);
    declare_parameter("sonar_pointcloud", std::string("/wlsonar/pointcloud"));
    declare_parameter("namespace", std::string("Passive"));
}

} // namespace passive_stereo_capture
