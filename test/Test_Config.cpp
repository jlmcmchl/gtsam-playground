/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <gtest/gtest.h>

#include <wpi/nt/NetworkTableInstance.hpp>

#include "config.h"
#include "config_listener.h"

TEST(ConfigTest, LoadGood) {
  LocalizerConfig config = ParseConfig("test/resources/good_config.json");
  config.print();
}

// The tag layout topic takes WPILib 2027 fields JSON and the older
// AprilTagFieldLayout JSON. Uses NT locally (no server needed).
TEST(ConfigTest, TagLayoutAcceptsBothJsonFormats) {
  LocalizerConfig c{.rootTableName = "/tag_layout_test"};
  ConfigListener listener{c};
  auto pub = wpi::nt::NetworkTableInstance::GetDefault()
                 .GetStringTopic(c.rootTableName + "/input/tag_layout")
                 .Publish();
  constexpr const char *kTag =
      R"({"ID": 7, "pose": {"translation": {"x": 1, "y": 2, "z": 3},
          "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}})";
  for (std::string layout : {
           std::string{R"({"name": "t", "season": "s", "game": "g",
                         "program": "frc", "field-dimensions":
                         {"length": 16, "width": 8}, "field-tags": [)"} +
               kTag + "]}",
           std::string{R"({"field": {"length": 16, "width": 8}, "tags": [)"} +
               kTag + "]}",
       }) {
    pub.Set(layout);
    auto tags = listener.NewTagLayout();
    ASSERT_TRUE(tags) << layout;
    ASSERT_EQ(tags->size(), 1u);
    EXPECT_EQ((*tags)[0].ID, 7);
    EXPECT_DOUBLE_EQ((*tags)[0].pose.Y().value(), 2);
  }
}
