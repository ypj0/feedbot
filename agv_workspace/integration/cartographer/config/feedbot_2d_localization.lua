-- Feedbot pure localization against an existing Cartographer pbstream state.
-- Requires load_state_filename to point at a mapping output.

include "feedbot_2d_mapping.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}
POSE_GRAPH.optimize_every_n_nodes = 60

-- 局部重定位窗口：全图 7m/180° 搜索会占满 4 核 CPU 并拖垮 Nav2 规划。
-- 全局初值由切换地图/上桩播种提供，这里只做局部找回。
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 2.5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(60.)

return options
