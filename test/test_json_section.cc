#include "mslam/config/JsonSection.hh"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace {

TEST(JsonSection, NamesItsKeys) {
  Json::Value value(Json::objectValue);
  EXPECT_EQ(mslam::JsonSection(value).path("voxel_size"), "voxel_size");
  EXPECT_EQ(mslam::JsonSection(value, "map").path("resolution"),
            "map.resolution");
}

// A missing member is added as null, which tests as empty().
TEST(JsonSection, ReadsMembersOfANullValue) {
  Json::Value value;
  mslam::JsonSection section(value, "map");
  EXPECT_FALSE(section.has("resolution"));
  EXPECT_TRUE(section.at("resolution").isNull());
  EXPECT_TRUE(section.has("resolution"));
}

TEST(JsonSection, NamesAnUnknownKey) {
  Json::Value value(Json::objectValue);
  value["known"] = 1;
  mslam::JsonSection section(value, "map");
  EXPECT_NO_THROW(section.rejectUnknownKeys({"known"}, "config"));
  value["other"] = 2;
  try {
    section.rejectUnknownKeys({"known"}, "config");
    FAIL() << "expected an error";
  } catch (const std::runtime_error &error) {
    EXPECT_STREQ(error.what(), "config: unknown key 'map.other'");
  }
}

TEST(JsonSection, OnlyAnIntegerTokenIsOne) {
  EXPECT_TRUE(mslam::isIntegerToken(Json::Value(2)));
  EXPECT_TRUE(mslam::isIntegerToken(Json::Value(2U)));
  EXPECT_FALSE(mslam::isIntegerToken(Json::Value(2.0)));
  EXPECT_FALSE(mslam::isIntegerToken(Json::Value("2")));
  EXPECT_FALSE(mslam::isIntegerToken(Json::Value(true)));
}

TEST(JsonSection, ReadsAnArrayOfFiniteNumbersOrNothing) {
  Json::Value array(Json::arrayValue);
  array.append(1.5);
  array.append(-2);
  std::array<double, 2> out{7.0, 7.0};
  EXPECT_TRUE(mslam::readFiniteNumbers(array, out, 2.0));
  EXPECT_EQ(out, (std::array<double, 2>{1.5, -2.0}));

  const std::array<double, 2> kept = out;
  EXPECT_FALSE(mslam::readFiniteNumbers(array, out, 1.9)); // too large
  std::array<double, 3> three{};
  EXPECT_FALSE(mslam::readFiniteNumbers(array, three, 10.0)); // wrong length
  array[1] = "2";
  EXPECT_FALSE(mslam::readFiniteNumbers(array, out, 10.0));
  array[1] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(mslam::readFiniteNumbers(
      array, out, std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(mslam::readFiniteNumbers(Json::Value(1.0), out, 10.0));
  EXPECT_EQ(out, kept);
}

} // namespace
