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

#pragma once

#include <wpi/util/SymbolExports.hpp>
#include <wpi/util/struct/Struct.hpp>

#include "TagDetection.h"

template <> struct WPILIB_DLLEXPORT wpi::util::Struct<TagDetection> {
  static constexpr std::string_view GetTypeName() { return "TagDetection"; }

  static constexpr size_t GetSize() { return ((8 * 2) * 4 + 4); }

  static constexpr std::string_view GetSchema() {
    return "uint32 id;double cx1;double cy1;double cx2;double cy2;double "
           "cx3;double cy3;double cx4;double cy4";
  }

  // MSVC /O2 (seen on 14.43 and 14.52) miscompiles this when inlined into
  // StructArraySubscriber::ReadQueue: it builds each corner from the x load
  // alone (unpcklpd), so every corner comes out as {x, x}. Keep it out of
  // line there.
#ifdef _MSC_VER
  __declspec(noinline)
#endif
  static TagDetection Unpack(std::span<const uint8_t> data) {
    return TagDetection{
        wpi::util::UnpackStruct<int32_t, 0>(data),
        {
            {
                wpi::util::UnpackStruct<double, 4 + 8 * 0>(data),
                wpi::util::UnpackStruct<double, 4 + 8 * 1>(data),
            },
            {
                wpi::util::UnpackStruct<double, 4 + 8 * 2>(data),
                wpi::util::UnpackStruct<double, 4 + 8 * 3>(data),
            },
            {
                wpi::util::UnpackStruct<double, 4 + 8 * 4>(data),
                wpi::util::UnpackStruct<double, 4 + 8 * 5>(data),
            },
            {
                wpi::util::UnpackStruct<double, 4 + 8 * 6>(data),
                wpi::util::UnpackStruct<double, 4 + 8 * 7>(data),
            },
        }};
  }

  static void Pack(std::span<uint8_t> data, const TagDetection &value) {
    wpi::util::PackStruct<0>(data, value.id);
    wpi::util::PackStruct<4 + 8 * 0>(data, value.corners[0].first);
    wpi::util::PackStruct<4 + 8 * 1>(data, value.corners[0].second);
    wpi::util::PackStruct<4 + 8 * 2>(data, value.corners[1].first);
    wpi::util::PackStruct<4 + 8 * 3>(data, value.corners[1].second);
    wpi::util::PackStruct<4 + 8 * 4>(data, value.corners[2].first);
    wpi::util::PackStruct<4 + 8 * 5>(data, value.corners[2].second);
    wpi::util::PackStruct<4 + 8 * 6>(data, value.corners[3].first);
    wpi::util::PackStruct<4 + 8 * 7>(data, value.corners[3].second);
  }
};

static_assert(wpi::util::StructSerializable<TagDetection>);
