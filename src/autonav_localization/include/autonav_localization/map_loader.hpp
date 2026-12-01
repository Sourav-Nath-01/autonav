// Loads a map_server-style occupancy map (YAML + PGM) into an autonav::OccupancyGrid.
//
// This exists so the localization stack runs without nav2_map_server: one fewer heavyweight
// dependency, and the decode rule that turns greyscale into occupancy becomes unit-testable.
// The thresholding follows nav2_map_server exactly, so a map loaded here and the same map
// loaded by Nav2 agree cell for cell -- which matters when Nav2/AMCL is used as the baseline.
#pragma once

#include <cstdint>
#include <string>

#include "autonav_core/occupancy_grid.hpp"

namespace autonav_localization
{

/// The fields of a map_server map YAML that affect decoding.
struct MapMetadata
{
  std::string image_path;        ///< resolved against the YAML file's own directory
  double resolution{0.05};       ///< metres per cell
  double origin_x{0.0};          ///< world position of the outer corner of cell (0, 0)
  double origin_y{0.0};
  double origin_yaw{0.0};        ///< must be ~0: the core grid is axis-aligned
  bool negate{false};            ///< if set, darker pixels mean free rather than occupied
  double occupied_thresh{0.65};  ///< occupancy above this becomes 100
  double free_thresh{0.196};     ///< occupancy strictly below this becomes 0
  std::string mode{"trinary"};   ///< only "trinary" is supported
};

/// Parse a map YAML. Throws std::runtime_error if the file is missing or a key is absent.
MapMetadata readMapYaml(const std::string & yaml_path);

/// Read the PGM named by `meta` and decode it with `meta`'s thresholds.
/// Throws std::runtime_error on an unreadable or malformed image.
autonav::OccupancyGrid loadMap(const MapMetadata & meta);

/// readMapYaml() followed by loadMap().
autonav::OccupancyGrid loadMapFromYaml(const std::string & yaml_path);

/// Greyscale value -> occupancy value, using the nav2_map_server trinary rule.
/// Exposed for testing: this single line is where an off-by-one convention would hide.
std::int8_t decodeTrinary(unsigned gray, unsigned max_value, const MapMetadata & meta);

}  // namespace autonav_localization
