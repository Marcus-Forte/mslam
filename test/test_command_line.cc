#include "mslam/utils/CommandLine.hh"

#include <gtest/gtest.h>

#include <array>
#include <string>
#include <vector>

namespace {

using mslam::cli::Arguments;
using mslam::cli::parseNumber;
using mslam::cli::parseNumberList;
using mslam::cli::parseOnOff;

/// argv as main() gets it, from string literals.
class Argv {
public:
  explicit Argv(std::vector<std::string> words) : words_(std::move(words)) {
    for (auto &word : words_) {
      pointers_.push_back(word.data());
    }
  }
  Arguments arguments() const {
    return {static_cast<int>(pointers_.size()), pointers_.data()};
  }

private:
  std::vector<std::string> words_;
  std::vector<char *> pointers_;
};

TEST(CommandLineArguments, WalksPastTheProgramName) {
  const Argv argv({"tool", "a", "b"});
  Arguments arguments = argv.arguments();
  ASSERT_TRUE(arguments.next());
  EXPECT_STREQ(arguments.current(), "a");
  ASSERT_TRUE(arguments.next());
  EXPECT_STREQ(arguments.current(), "b");
  EXPECT_FALSE(arguments.next());
}

TEST(CommandLineArguments, OnlyTheProgramName) {
  const Argv argv({"tool"});
  Arguments arguments = argv.arguments();
  EXPECT_FALSE(arguments.next());
}

TEST(CommandLineArguments, TellsOptionsFromPositionals) {
  const Argv argv({"tool", "-c", "--map", "-", "file", ""});
  Arguments arguments = argv.arguments();
  for (const bool option : {true, true, false, false, false}) {
    ASSERT_TRUE(arguments.next());
    EXPECT_EQ(arguments.isOption(), option) << arguments.current();
  }
}

TEST(CommandLineArguments, ValueConsumesTheNextArgument) {
  const Argv argv({"tool", "-t", "--odd", "rest"});
  Arguments arguments = argv.arguments();
  ASSERT_TRUE(arguments.next());
  EXPECT_STREQ(arguments.value(), "--odd");
  EXPECT_STREQ(arguments.current(), "--odd");
  ASSERT_TRUE(arguments.next());
  EXPECT_STREQ(arguments.current(), "rest");
  EXPECT_EQ(arguments.value(), nullptr);
  EXPECT_STREQ(arguments.current(), "rest");
  EXPECT_FALSE(arguments.next());
}

TEST(CommandLineArguments, ReportsAMissingRequiredValue) {
  const Argv argv({"tool", "-o", "out", "--every"});
  Arguments arguments = argv.arguments();
  ASSERT_TRUE(arguments.next());
  testing::internal::CaptureStderr();
  EXPECT_STREQ(arguments.requiredValue(), "out");
  EXPECT_EQ(testing::internal::GetCapturedStderr(), "");

  ASSERT_TRUE(arguments.next());
  testing::internal::CaptureStderr();
  EXPECT_EQ(arguments.requiredValue(), nullptr);
  EXPECT_EQ(testing::internal::GetCapturedStderr(),
            "error: --every needs a value\n");
}

TEST(CommandLineNumbers, TakesTheWholeText) {
  EXPECT_EQ(parseNumber<int>("-3"), -3);
  EXPECT_EQ(parseNumber<unsigned>("12"), 12U);
  EXPECT_EQ(parseNumber<double>("0.25"), 0.25);
  EXPECT_EQ(parseNumber<float>("1e2"), 100.0F);
  for (const char *text : {"", "+1", " 1", "1 ", "1x", "zz"}) {
    EXPECT_FALSE(parseNumber<int>(text)) << text;
    EXPECT_FALSE(parseNumber<double>(text)) << text;
  }
  EXPECT_FALSE(parseNumber<unsigned>("-1"));
  EXPECT_FALSE(parseNumber<int>("99999999999999999999"));
  EXPECT_FALSE(parseNumber<int>("1.5"));
}

TEST(CommandLineNumbers, LeavesInfinityToTheCaller) {
  ASSERT_TRUE(parseNumber<double>("inf"));
  EXPECT_TRUE(std::isinf(*parseNumber<double>("inf")));
}

TEST(CommandLineLists, ReadsFiniteNumbers) {
  EXPECT_EQ(parseNumberList("1,-2.5,0"), (std::vector<double>{1.0, -2.5, 0.0}));
  EXPECT_EQ(parseNumberList("7"), std::vector<double>{7.0});
  EXPECT_EQ(parseNumberList("7,"), std::vector<double>{7.0});
  for (const char *text : {"", ",", "1,,2", "1,x", "1,inf", "nan"}) {
    EXPECT_TRUE(parseNumberList(text).empty()) << text;
  }
}

TEST(CommandLineOnOff, KnowsTwoWords) {
  EXPECT_EQ(parseOnOff("on"), true);
  EXPECT_EQ(parseOnOff("off"), false);
  EXPECT_FALSE(parseOnOff("true"));
  EXPECT_FALSE(parseOnOff(""));
}

} // namespace
