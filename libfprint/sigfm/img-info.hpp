// SIGFM algorithm for libfprint (revo-linux enhanced RootSIFT + 2D Rigid + Dense Ridge NCC)

// Copyright (C) 2022 Matthieu CHARETTE <matthieu.charette@gmail.com>
// Copyright (c) 2022 Natasha England-Elbro <natasha@natashaee.me>
// Copyright (c) 2022 Timur Mangliev <tigrmango@gmail.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later
//

#pragma once

#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

struct SigfmImgInfo {
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors; // CV_32F unit-L2 RootSIFT descriptors
    cv::Mat ridge_i8;    // CV_8SC1 bandpass ridge map: -128 = background mask 0, [-127, 127] = ridge
    int32_t upscale = 2; // keypoint coord scale relative to ridge_i8
};
