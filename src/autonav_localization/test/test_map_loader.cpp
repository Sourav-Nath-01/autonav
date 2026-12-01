#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include "autonav_localization/map_loader.hpp"

using autonav::OccupancyGrid;
using namespace autonav_localization;  // NOLINT(build/namespaces)

namespace
{

/// Fixtures are written into a unique directory under the build tree's temp area and
/// removed afterwards, so the tests never depend on an installed map.
class MapLoaderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dir_ = std::filesystem::temp_directory_path() /
      ("autonav_map_test_" + std::to_string(::getpid()) + "_" +
      ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::create_directories(dir_);
  }

  void TearDown() override
  {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }

  /// Write a binary P5 PGM. `rows` is given top-row-first, exactly as PGM stores it.
  std::string writePgm(
    const std::string & name, const std::vector<std::vector<unsigned char>> & rows)
  {
    const auto path = (dir_ / name).string();
    std::ofstream out(path, std::ios::binary);
    out << "P5\n" << rows.front().size() << " " << rows.size() << "\n255\n";
    for (const auto & row : rows) {
      out.write(reinterpret_cast<const char *>(row.data()),
        static_cast<std::streamsize>(row.size()));
    }
    return path;
  }

  std::string writeYaml(const std::string & name, const std::string & body)
  {
    const auto path = (dir_ / name).string();
    std::ofstream(path) << body;
    return path;
  }

  std::filesystem::path dir_;
};

}  // namespace

// ------------------------------------------------------------------ decode rule

TEST(DecodeTrinary, UsesTheMapServerThresholds)
{
  MapMetadata meta;  // defaults: occupied 0.65, free 0.196, not negated
  EXPECT_EQ(decodeTrinary(0, 255, meta), OccupancyGrid::kOccupied);
  EXPECT_EQ(decodeTrinary(254, 255, meta), OccupancyGrid::kFree);
  // 205 is the grey that map_server writes for "unknown": occupancy is exactly 0.196,
  // and the free comparison is strict, so it must stay unknown rather than become free.
  EXPECT_EQ(decodeTrinary(205, 255, meta), OccupancyGrid::kUnknown);
}

TEST(DecodeTrinary, AFreeThresholdOfQuarterWouldSwallowTheUnknownBand)
{
  // Guards the bug this project hit: with free_thresh 0.25 the whole 205 band outside the
  // warehouse decodes as free space, so global localization scatters particles outdoors.
  MapMetadata meta;
  meta.free_thresh = 0.25;
  EXPECT_EQ(decodeTrinary(205, 255, meta), OccupancyGrid::kFree);
}

TEST(DecodeTrinary, NegateInvertsTheShading)
{
  MapMetadata meta;
  meta.negate = true;
  EXPECT_EQ(decodeTrinary(255, 255, meta), OccupancyGrid::kOccupied);
  EXPECT_EQ(decodeTrinary(0, 255, meta), OccupancyGrid::kFree);
}

// ------------------------------------------------------------------ image parsing

TEST_F(MapLoaderTest, PgmRowsAreFlippedSoRowZeroSitsAtTheOrigin)
{
  // Top PGM row is occupied, bottom row is free. In the grid, y = 0 is the bottom.
  const auto image = writePgm("flip.pgm", {{0, 0, 0}, {254, 254, 254}});
  MapMetadata meta;
  meta.image_path = image;
  const auto grid = loadMap(meta);

  ASSERT_EQ(grid.width(), 3);
  ASSERT_EQ(grid.height(), 2);
  for (int mx = 0; mx < 3; ++mx) {
    EXPECT_EQ(grid.at(mx, 0), OccupancyGrid::kFree) << "bottom row, x = " << mx;
    EXPECT_EQ(grid.at(mx, 1), OccupancyGrid::kOccupied) << "top row, x = " << mx;
  }
}

TEST_F(MapLoaderTest, ParsesAsciiPgmWithComments)
{
  const auto path = (dir_ / "ascii.pgm").string();
  std::ofstream(path) << "P2\n# written by a comment-happy tool\n2 2\n255\n0 254\n254 0\n";
  MapMetadata meta;
  meta.image_path = path;
  const auto grid = loadMap(meta);

  EXPECT_EQ(grid.at(0, 1), OccupancyGrid::kOccupied);  // top-left
  EXPECT_EQ(grid.at(1, 1), OccupancyGrid::kFree);
  EXPECT_EQ(grid.at(0, 0), OccupancyGrid::kFree);      // bottom-left
  EXPECT_EQ(grid.at(1, 0), OccupancyGrid::kOccupied);
}

TEST_F(MapLoaderTest, RejectsATruncatedImage)
{
  const auto path = (dir_ / "short.pgm").string();
  std::ofstream out(path, std::ios::binary);
  out << "P5\n4 4\n255\n";
  const char partial[4] = {0, 0, 0, 0};  // 4 of the promised 16 pixels
  out.write(partial, 4);
  out.close();

  MapMetadata meta;
  meta.image_path = path;
  EXPECT_THROW(loadMap(meta), std::runtime_error);
}

TEST_F(MapLoaderTest, RejectsANonPgmImage)
{
  const auto path = (dir_ / "map.png").string();
  std::ofstream(path, std::ios::binary) << "\x89PNG\r\n";
  MapMetadata meta;
  meta.image_path = path;
  EXPECT_THROW(loadMap(meta), std::runtime_error);
}

TEST_F(MapLoaderTest, RejectsAMissingImage)
{
  MapMetadata meta;
  meta.image_path = (dir_ / "absent.pgm").string();
  EXPECT_THROW(loadMap(meta), std::runtime_error);
}

// ------------------------------------------------------------------ YAML parsing

TEST_F(MapLoaderTest, ResolvesTheImagePathRelativeToTheYaml)
{
  writePgm("tiny.pgm", {{254}});
  const auto yaml = writeYaml("tiny.yaml",
    "image: tiny.pgm\nresolution: 0.05\norigin: [-0.5, -0.25, 0.0]\n"
    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n");

  const auto meta = readMapYaml(yaml);
  EXPECT_EQ(meta.image_path, (dir_ / "tiny.pgm").string());
  EXPECT_NEAR(meta.resolution, 0.05, 1e-12);
  EXPECT_NEAR(meta.origin_x, -0.5, 1e-12);
  EXPECT_NEAR(meta.origin_y, -0.25, 1e-12);
  EXPECT_FALSE(meta.negate);

  // The loader must carry the origin through to the grid, or every pose is offset.
  const auto grid = loadMapFromYaml(yaml);
  EXPECT_NEAR(grid.originX(), -0.5, 1e-12);
  EXPECT_NEAR(grid.originY(), -0.25, 1e-12);
  EXPECT_NEAR(grid.resolution(), 0.05, 1e-12);
}

TEST_F(MapLoaderTest, OptionalKeysFallBackToMapServerDefaults)
{
  writePgm("bare.pgm", {{205}});
  const auto yaml = writeYaml("bare.yaml", "image: bare.pgm\nresolution: 0.1\norigin: [0, 0]\n");
  const auto meta = readMapYaml(yaml);
  EXPECT_NEAR(meta.occupied_thresh, 0.65, 1e-12);
  EXPECT_NEAR(meta.free_thresh, 0.196, 1e-12);
  EXPECT_EQ(meta.mode, "trinary");
  EXPECT_EQ(loadMap(meta).at(0, 0), OccupancyGrid::kUnknown);
}

TEST_F(MapLoaderTest, RejectsAMissingYaml)
{
  EXPECT_THROW(readMapYaml((dir_ / "nope.yaml").string()), std::runtime_error);
}

TEST_F(MapLoaderTest, RejectsAYamlWithoutAnImageKey)
{
  const auto yaml = writeYaml("noimage.yaml", "resolution: 0.05\norigin: [0, 0, 0]\n");
  EXPECT_THROW(readMapYaml(yaml), std::runtime_error);
}

TEST_F(MapLoaderTest, RejectsARotatedOrigin)
{
  writePgm("rot.pgm", {{254}});
  const auto yaml = writeYaml("rot.yaml", "image: rot.pgm\nresolution: 0.05\norigin: [0, 0, 1.2]\n");
  EXPECT_THROW(readMapYaml(yaml), std::runtime_error);
}

TEST_F(MapLoaderTest, RejectsANonPositiveResolution)
{
  writePgm("zero.pgm", {{254}});
  const auto yaml = writeYaml("zero.yaml", "image: zero.pgm\nresolution: 0\norigin: [0, 0, 0]\n");
  EXPECT_THROW(readMapYaml(yaml), std::runtime_error);
}

TEST_F(MapLoaderTest, RejectsAnUnsupportedMode)
{
  writePgm("scale.pgm", {{254}});
  const auto yaml = writeYaml("scale.yaml",
    "image: scale.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nmode: scale\n");
  EXPECT_THROW(readMapYaml(yaml), std::runtime_error);
}

// ------------------------------------------------------------------ the shipped map

TEST(WarehouseMap, DecodesIntoFreeInteriorWallsAndUnknownExterior)
{
#ifndef AUTONAV_WAREHOUSE_MAP_YAML
  GTEST_SKIP() << "warehouse map path not configured";
#else
  const std::string yaml = AUTONAV_WAREHOUSE_MAP_YAML;
  if (!std::filesystem::exists(yaml)) {
    GTEST_SKIP() << "warehouse map not generated yet: " << yaml;
  }
  const auto grid = loadMapFromYaml(yaml);
  EXPECT_EQ(grid.width(), 304);
  EXPECT_EQ(grid.height(), 224);
  EXPECT_NEAR(grid.resolution(), 0.05, 1e-12);

  int mx = 0;
  int my = 0;
  // The robot's spawn point (1, 1) is inside the warehouse and must be free.
  ASSERT_TRUE(grid.worldToMap(1.0, 1.0, mx, my));
  EXPECT_TRUE(grid.isFree(mx, my)) << "spawn cell is not free";

  // A point well outside the 14 x 10 m building must be unknown, not free: otherwise
  // initializeUniform() seeds particles outdoors.
  ASSERT_TRUE(grid.worldToMap(-0.4, -0.4, mx, my));
  EXPECT_EQ(grid.at(mx, my), OccupancyGrid::kUnknown) << "exterior cell leaked into free space";

  // The south wall runs along y = -0.1, 0.2 m thick.
  ASSERT_TRUE(grid.worldToMap(7.0, -0.1, mx, my));
  EXPECT_TRUE(grid.isOccupied(mx, my)) << "south wall is missing";

  // Sanity on the overall mix, so a silently blank map cannot pass.
  int free_cells = 0;
  int occupied_cells = 0;
  int unknown_cells = 0;
  for (int y = 0; y < grid.height(); ++y) {
    for (int x = 0; x < grid.width(); ++x) {
      const auto v = grid.at(x, y);
      if (v == OccupancyGrid::kUnknown) {
        ++unknown_cells;
      } else if (v >= 65) {
        ++occupied_cells;
      } else {
        ++free_cells;
      }
    }
  }
  EXPECT_EQ(free_cells, 49884);
  EXPECT_EQ(occupied_cells, 10020);
  EXPECT_EQ(unknown_cells, 8192);
#endif
}
