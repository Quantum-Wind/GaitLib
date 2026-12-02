// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <string>

#include <gtest/gtest.h>

#include "LoadCellStream.h"

TEST(LoadCellStreamTest, ParsesNumbersAndSkipsText) {
  EXPECT_EQ(LoadCellStream::ParseLine("123456"), 123456.0);
  EXPECT_EQ(LoadCellStream::ParseLine("  -12.5\r"), -12.5);
  EXPECT_FALSE(LoadCellStream::ParseLine(""));
  EXPECT_FALSE(LoadCellStream::ParseLine(" \r"));
  EXPECT_FALSE(LoadCellStream::ParseLine("HX711 ready"));
  EXPECT_FALSE(LoadCellStream::ParseLine("12 34"));
  EXPECT_FALSE(LoadCellStream::ParseLine("nan"));
  EXPECT_FALSE(LoadCellStream::ParseLine("1e999"));
}

TEST(LoadCellStreamTest, JoinsLinesSplitAcrossChunks) {
  LoadCellStream stream;
  EXPECT_FALSE(stream.Feed("12"));
  EXPECT_FALSE(stream.Feed("34"));
  EXPECT_EQ(stream.Feed("5\r\n6"), 12345.0);
  EXPECT_EQ(stream.Feed("7\n"), 67.0);
}

TEST(LoadCellStreamTest, ReturnsNewestReadingInAChunk) {
  LoadCellStream stream;
  EXPECT_EQ(stream.Feed("1\n2\nboot\n3\n4"), 3.0);
  EXPECT_FALSE(stream.Feed("debug\n"));
}

TEST(LoadCellStreamTest, DropsALineThatNeverEnds) {
  LoadCellStream stream;
  std::string noise(LoadCellStream::kMaxLineLength + 10, '1');
  EXPECT_FALSE(stream.Feed(noise));
  // The overflowed line is discarded at its end; the next one parses.
  EXPECT_FALSE(stream.Feed("\n"));
  EXPECT_EQ(stream.Feed("42\n"), 42.0);
}
