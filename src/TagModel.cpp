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

#include "TagModel.h"

#include <wpi/fields/fields.hpp>

#include "gtsam_utils.h"

using gtsam::Cal3_S2;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using std::map;
using std::vector;

namespace {

map<int, Pose3> TagLayoutToMap(const vector<wpi::fields::FieldTag> &tags) {
  map<int, Pose3> worldTtags;

  for (const wpi::fields::FieldTag &tag : tags) {
    worldTtags[tag.ID] = Pose3dToGtsamPose3(tag.pose);
  }

  return worldTtags;
}

inline const vector<wpi::fields::FieldTag> kDefaultLayout{
    wpi::fields::GetField(wpi::fields::FieldId::FRC_2025_REEFSCAPE_WELDED)
        .GetTags()};

// FRC 36h11 tags: 6.5 in black square (the corners we detect)
// ponytail: fixed; make it config/layout-driven if a field uses another size.
constexpr double kTagWidthM = 6.5 * 25.4 / 1000.0;
vector<Point3> tagToCorners{
    {0, -kTagWidthM / 2.0, -kTagWidthM / 2.0},
    {0, kTagWidthM / 2.0, -kTagWidthM / 2.0},
    {0, kTagWidthM / 2.0, kTagWidthM / 2.0},
    {0, -kTagWidthM / 2.0, kTagWidthM / 2.0},
};

map<int, Pose3> worldTtags = TagLayoutToMap(kDefaultLayout);
} // namespace

namespace TagModel {

void SetLayout(const vector<wpi::fields::FieldTag> &tags) {
  worldTtags = TagLayoutToMap(tags);
}

std::optional<vector<Point3>> WorldToCorners(int id) {
  auto maybePose = worldTtags.find(id);
  if (maybePose == worldTtags.end()) {
    return std::nullopt;
  }
  Pose3 worldTtag = maybePose->second;

  vector<Point3> out(4);
  std::transform(
      tagToCorners.begin(), tagToCorners.end(), out.begin(),
      [&worldTtag](const auto &p) { return worldTtag.transformFrom(p); });

  return out;
}

vector<wpi::math::Pose3d> SeenTagPoses(std::span<const TagDetection> tags) {
  vector<wpi::math::Pose3d> out;
  out.reserve(tags.size());
  for (const auto &t : tags) {
    if (auto it = worldTtags.find(t.id); it != worldTtags.end()) {
      out.push_back(GtsamToFrcPose3d(it->second));
    }
  }
  return out;
}
} // namespace TagModel
