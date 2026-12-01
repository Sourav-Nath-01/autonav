#include "autonav_localization/map_loader.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace autonav_localization
{
namespace
{

/// Read one whitespace-separated PGM header token, skipping '#' comments to end of line.
unsigned readHeaderToken(std::istream & in, const std::string & path)
{
  int c = in.get();
  for (;;) {
    while (std::isspace(c)) {
      c = in.get();
    }
    if (c != '#') {
      break;
    }
    while (c != '\n' && c != EOF) {
      c = in.get();
    }
  }
  if (!std::isdigit(c)) {
    throw std::runtime_error("Malformed PGM header in " + path);
  }
  unsigned value = 0;
  while (std::isdigit(c)) {
    value = value * 10 + static_cast<unsigned>(c - '0');
    c = in.get();
  }
  in.unget();  // the delimiter may be the single whitespace before binary pixel data
  return value;
}

}  // namespace

std::int8_t decodeTrinary(unsigned gray, unsigned max_value, const MapMetadata & meta)
{
  // nav2_map_server: shade = gray / max; occupancy = shade when negated, else 1 - shade.
  const double shade = static_cast<double>(gray) / static_cast<double>(max_value);
  const double occupancy = meta.negate ? shade : 1.0 - shade;

  if (occupancy > meta.occupied_thresh) {
    return autonav::OccupancyGrid::kOccupied;
  }
  if (occupancy < meta.free_thresh) {
    return autonav::OccupancyGrid::kFree;
  }
  return autonav::OccupancyGrid::kUnknown;
}

MapMetadata readMapYaml(const std::string & yaml_path)
{
  if (!std::filesystem::exists(yaml_path)) {
    throw std::runtime_error("Map YAML not found: " + yaml_path);
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("Could not parse " + yaml_path + ": " + e.what());
  }

  const auto require = [&root, &yaml_path](const char * key) {
      if (!root[key]) {
        throw std::runtime_error(
          std::string("Map YAML ") + yaml_path + " is missing the '" + key + "' key");
      }
      return root[key];
    };

  MapMetadata meta;
  const auto image = require("image").as<std::string>();
  // map_server resolves a relative image path against the YAML's directory, not the cwd.
  const std::filesystem::path image_path(image);
  meta.image_path = image_path.is_absolute()
    ? image_path.string()
    : (std::filesystem::path(yaml_path).parent_path() / image_path).string();

  meta.resolution = require("resolution").as<double>();
  if (meta.resolution <= 0.0) {
    throw std::runtime_error("Map resolution must be positive in " + yaml_path);
  }

  const auto origin = require("origin");
  if (!origin.IsSequence() || origin.size() < 2) {
    throw std::runtime_error("Map 'origin' must be a sequence [x, y, yaw] in " + yaml_path);
  }
  meta.origin_x = origin[0].as<double>();
  meta.origin_y = origin[1].as<double>();
  meta.origin_yaw = origin.size() > 2 ? origin[2].as<double>() : 0.0;
  if (std::abs(meta.origin_yaw) > 1e-6) {
    throw std::runtime_error(
      "Rotated maps are not supported (origin yaw = " + std::to_string(meta.origin_yaw) + ")");
  }

  // These four have map_server's defaults, so they stay optional.
  if (root["negate"]) {
    meta.negate = root["negate"].as<int>() != 0;
  }
  if (root["occupied_thresh"]) {
    meta.occupied_thresh = root["occupied_thresh"].as<double>();
  }
  if (root["free_thresh"]) {
    meta.free_thresh = root["free_thresh"].as<double>();
  }
  if (root["mode"]) {
    meta.mode = root["mode"].as<std::string>();
    if (meta.mode != "trinary") {
      throw std::runtime_error("Only mode 'trinary' is supported, got '" + meta.mode + "'");
    }
  }
  return meta;
}

autonav::OccupancyGrid loadMap(const MapMetadata & meta)
{
  std::ifstream in(meta.image_path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("Could not open map image: " + meta.image_path);
  }

  char magic[2] = {0, 0};
  in.read(magic, 2);
  const bool binary = magic[0] == 'P' && magic[1] == '5';
  const bool ascii = magic[0] == 'P' && magic[1] == '2';
  if (!binary && !ascii) {
    throw std::runtime_error(
      "Unsupported image format in " + meta.image_path + " (expected a P2 or P5 PGM)");
  }

  const unsigned width = readHeaderToken(in, meta.image_path);
  const unsigned height = readHeaderToken(in, meta.image_path);
  const unsigned max_value = readHeaderToken(in, meta.image_path);
  if (width == 0 || height == 0) {
    throw std::runtime_error("PGM has zero extent: " + meta.image_path);
  }
  if (max_value == 0 || max_value > 255) {
    throw std::runtime_error(
      "Only 8-bit PGMs are supported (max value " + std::to_string(max_value) + ")");
  }

  std::vector<unsigned char> pixels(static_cast<std::size_t>(width) * height);
  if (binary) {
    in.get();  // the single whitespace separating the header from the pixel block
    in.read(reinterpret_cast<char *>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
    if (in.gcount() != static_cast<std::streamsize>(pixels.size())) {
      throw std::runtime_error(
        "PGM is truncated: " + meta.image_path + " (expected " + std::to_string(pixels.size()) +
        " pixels, got " + std::to_string(in.gcount()) + ")");
    }
  } else {
    for (auto & pixel : pixels) {
      unsigned value = 0;
      if (!(in >> value)) {
        throw std::runtime_error("PGM is truncated: " + meta.image_path);
      }
      pixel = static_cast<unsigned char>(value);
    }
  }

  autonav::OccupancyGrid grid(
    static_cast<int>(width), static_cast<int>(height), meta.resolution, meta.origin_x,
    meta.origin_y);
  grid.setThresholds(
    static_cast<std::int8_t>(std::lround(meta.occupied_thresh * 100.0)),
    static_cast<std::int8_t>(std::lround(meta.free_thresh * 100.0)));

  // PGM rows run top-to-bottom (first row = largest y); the grid's row 0 is at the origin.
  for (unsigned row = 0; row < height; ++row) {
    const unsigned my = height - 1 - row;
    for (unsigned mx = 0; mx < width; ++mx) {
      const unsigned gray = pixels[static_cast<std::size_t>(row) * width + mx];
      grid.set(static_cast<int>(mx), static_cast<int>(my), decodeTrinary(gray, max_value, meta));
    }
  }
  return grid;
}

autonav::OccupancyGrid loadMapFromYaml(const std::string & yaml_path)
{
  return loadMap(readMapYaml(yaml_path));
}

}  // namespace autonav_localization
