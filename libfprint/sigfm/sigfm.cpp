// SIGFM algorithm for libfprint (revo-linux V5 enhanced matcher)
//
// Pipeline:
//   1. Foreground mask (suppresses unpressed bright air areas & 1-2px sensor border artifacts)
//   2. Local contrast normalization (Gaussian mean/std) + CLAHE + 2x bicubic upscaling (small sensors)
//   3. RootSIFT (L1-normalize -> sqrt -> L2-normalize)
//   4. Spatial-exclusion distinctiveness ratio (prevents multi-scale self-suppression while
//      rejecting repetitive parallel ridge patterns)
//   5. Top-K 1-point & 2-point deterministic 2D rigid pose proposals + Kabsch refinement
//   6. Guided spatial-exclusion verification + sub-pixel aligned Dense Ridge NCC +
//      8-direction peak sharpness check (eliminates parallel-stripe false accepts)
//
// Copyright (C) 2022 Matthieu CHARETTE <matthieu.charette@gmail.com>
// Copyright (c) 2022 Natasha England-Elbro <natasha@natashaee.me>
// Copyright (c) 2022 Timur Mangliev <tigrmango@gmail.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

#include "sigfm.h"
#include "binary.hpp"
#include "img-info.hpp"

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace {

constexpr uint32_t SIGFM_REVO_MAGIC = 0x52455635u; // "REV5"
constexpr int8_t RIDGE_BG_SENTINEL = -128;

// Tuned and cross-validated on CS9711 (68x118) 3-finger dataset (FAR=0/68, settled TPR=96.3%)
constexpr double CONTRAST_THRESH = 0.018;
constexpr double EDGE_THRESH = 16.0;
constexpr double SIFT_SIGMA = 1.3;
constexpr int MAX_KPS = 300;
constexpr double INIT_RATIO = 0.87;
constexpr double GUIDED_RATIO = 0.90;
constexpr double EXCL_RADIUS_NAT = 4.5;
constexpr double MAX_ROT_DEG = 65.0;
constexpr double ANGLE_TOL_DEG = 22.0;
constexpr double SCALE_RATIO_MAX = 1.45;
constexpr double REPROJ_TOL_NAT = 1.6;  // 3.2px at 2x
constexpr double GUIDED_TOL_NAT = 1.8;  // 3.6px at 2x
constexpr double NMS_RADIUS_NAT = 3.2;
constexpr int TOP_K_HYPS = 12;

inline double wrap_deg(double a)
{
    while (a > 180.0) a -= 360.0;
    while (a <= -180.0) a += 360.0;
    return a;
}

cv::Mat compute_fg_mask(const cv::Mat& raw)
{
    cv::Mat f;
    raw.convertTo(f, CV_32F);
    cv::Mat mean, sq_mean;
    cv::boxFilter(f, mean, CV_32F, cv::Size(9, 9), cv::Point(-1, -1), true, cv::BORDER_REPLICATE);
    cv::boxFilter(f.mul(f), sq_mean, CV_32F, cv::Size(9, 9), cv::Point(-1, -1), true, cv::BORDER_REPLICATE);
    cv::Mat var = cv::max(sq_mean - mean.mul(mean), 0.0f);

    cv::Mat mask(raw.size(), CV_8UC1, cv::Scalar(255));
    const int b_bottom = (raw.rows >= 32) ? 2 : 1;
    for (int y = 0; y < raw.rows; ++y) {
        uint8_t* mrow = mask.ptr<uint8_t>(y);
        const float* vrow = var.ptr<float>(y);
        const float* arow = mean.ptr<float>(y);
        for (int x = 0; x < raw.cols; ++x) {
            if (x < 1 || x >= raw.cols - 1 || y < 1 || y >= raw.rows - b_bottom) {
                mrow[x] = 0;
                continue;
            }
            // Bright flat unpressed air region
            if (vrow[x] < 35.0f && arow[x] > 200.0f) {
                mrow[x] = 0;
            }
        }
    }

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::Mat eroded;
    cv::erode(mask, eroded, kernel);
    return eroded;
}

void to_rootsift(cv::Mat& desc)
{
    if (desc.empty()) return;
    if (desc.type() != CV_32F) {
        desc.convertTo(desc, CV_32F);
    }
    for (int i = 0; i < desc.rows; ++i) {
        float* row = desc.ptr<float>(i);
        float l1 = 0.0f;
        for (int j = 0; j < desc.cols; ++j) l1 += std::abs(row[j]);
        float inv = 1.0f / (l1 + 1e-7f);
        float l2 = 0.0f;
        for (int j = 0; j < desc.cols; ++j) {
            float v = std::sqrt(std::max(0.0f, row[j] * inv));
            row[j] = v;
            l2 += v * v;
        }
        float inv_l2 = 1.0f / std::sqrt(l2 + 1e-12f);
        for (int j = 0; j < desc.cols; ++j) row[j] *= inv_l2;
    }
}

void unpack_ridge_and_mask(const cv::Mat& ridge_i8, cv::Mat& ridge_f, cv::Mat& fg_mask)
{
    ridge_f.create(ridge_i8.size(), CV_32F);
    fg_mask.create(ridge_i8.size(), CV_8UC1);
    for (int y = 0; y < ridge_i8.rows; ++y) {
        const int8_t* src = ridge_i8.ptr<int8_t>(y);
        float* rf = ridge_f.ptr<float>(y);
        uint8_t* fm = fg_mask.ptr<uint8_t>(y);
        for (int x = 0; x < ridge_i8.cols; ++x) {
            if (src[x] == RIDGE_BG_SENTINEL) {
                rf[x] = 0.0f;
                fm[x] = 0;
            } else {
                rf[x] = static_cast<float>(src[x]);
                fm[x] = 255;
            }
        }
    }
}

std::pair<double, int> eval_ncc(
    const cv::Mat& r1, const cv::Mat& m1,
    const cv::Mat& r2, const cv::Mat& m2,
    double theta, double tx_nat, double ty_nat, int min_px)
{
    const double ct = std::cos(theta);
    const double st = std::sin(theta);
    cv::Matx23d M(ct, -st, tx_nat,
                  st,  ct, ty_nat);

    cv::Mat warped_r, warped_m;
    cv::warpAffine(r1, warped_r, M, r2.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::warpAffine(m1, warped_m, M, m2.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));

    int n = 0;
    double s1 = 0.0, s2 = 0.0, s11 = 0.0, s22 = 0.0, s12 = 0.0;
    for (int y = 0; y < r2.rows; ++y) {
        const uint8_t* wm = warped_m.ptr<uint8_t>(y);
        const uint8_t* dm = m2.ptr<uint8_t>(y);
        const float* wr = warped_r.ptr<float>(y);
        const float* dr = r2.ptr<float>(y);
        for (int x = 0; x < r2.cols; ++x) {
            if (!(wm[x] & dm[x])) continue;
            double v1 = wr[x];
            double v2 = dr[x];
            n++;
            s1 += v1;
            s2 += v2;
            s11 += v1 * v1;
            s22 += v2 * v2;
            s12 += v1 * v2;
        }
    }
    if (n < min_px) return {0.0, n};

    double mean1 = s1 / n;
    double mean2 = s2 / n;
    double v1 = s11 - n * mean1 * mean1;
    double v2 = s22 - n * mean2 * mean2;
    if (v1 <= 1e-4 || v2 <= 1e-4) return {0.0, n};
    return {(s12 - n * mean1 * mean2) / std::sqrt(v1 * v2), n};
}

struct PoseNcc {
    double ncc = 0.0;
    double sharpness = 0.0;
    int overlap_px = 0;
};

PoseNcc eval_ncc_with_sharpness(
    const cv::Mat& r1, const cv::Mat& m1,
    const cv::Mat& r2, const cv::Mat& m2,
    double theta, double tx_nat, double ty_nat, int min_px)
{
    PoseNcc pn;
    auto [best_ncc, best_ov] = eval_ncc(r1, m1, r2, m2, theta, tx_nat, ty_nat, min_px);
    double bx = tx_nat, by = ty_nat;
    if (best_ov >= min_px) {
        static constexpr double offs1[4][2] = {{-1.0, 0.0}, {1.0, 0.0}, {0.0, -1.0}, {0.0, 1.0}};
        for (const auto& o : offs1) {
            auto [v, ov] = eval_ncc(r1, m1, r2, m2, theta, tx_nat + o[0], ty_nat + o[1], min_px);
            if (ov >= min_px && v > best_ncc) {
                best_ncc = v;
                best_ov = ov;
                bx = tx_nat + o[0];
                by = ty_nat + o[1];
            }
        }
        static constexpr double offs2[4][2] = {{-0.5, 0.0}, {0.5, 0.0}, {0.0, -0.5}, {0.0, 0.5}};
        double cx = bx, cy = by;
        for (const auto& o : offs2) {
            auto [v, ov] = eval_ncc(r1, m1, r2, m2, theta, cx + o[0], cy + o[1], min_px);
            if (ov >= min_px && v > best_ncc) {
                best_ncc = v;
                best_ov = ov;
                bx = cx + o[0];
                by = cy + o[1];
            }
        }
    }

    pn.ncc = best_ncc;
    pn.overlap_px = best_ov;
    if (best_ov < min_px || best_ncc < 0.25) return pn;

    const int ring_min_px = std::max(300, min_px * 5 / 6);
    double max_ring = -1.0;
    for (int k = 0; k < 8; ++k) {
        double a = k * (M_PI / 4.0);
        auto [v, ov] = eval_ncc(r1, m1, r2, m2, theta,
                                bx + 7.5 * std::cos(a), by + 7.5 * std::sin(a), ring_min_px);
        if (ov >= ring_min_px) max_ring = std::max(max_ring, v);
    }
    if (max_ring < -0.5) max_ring = 0.0;
    pn.sharpness = std::max(0.0, best_ncc - std::max(0.0, max_ring));
    return pn;
}

struct Cand {
    int i1, i2;
    cv::Point2f p1, p2;
    float a1, a2;
    float ratio;
};

struct Hyp {
    double theta, tx, ty;
    int inliers;
    double quality;
};

} // namespace

namespace bin {

template<>
struct serializer<SigfmImgInfo> : public std::true_type {
    static void serialize(const SigfmImgInfo& info, stream& out)
    {
        cv::Mat desc_cont = info.descriptors.isContinuous() ? info.descriptors : info.descriptors.clone();
        cv::Mat ridge_cont = info.ridge_i8.isContinuous() ? info.ridge_i8 : info.ridge_i8.clone();
        out << SIGFM_REVO_MAGIC << info.upscale << info.keypoints << desc_cont << ridge_cont;
    }
};

template<>
struct deserializer<SigfmImgInfo> : public std::true_type {
    static SigfmImgInfo deserialize(stream& in)
    {
        uint32_t magic = 0;
        in >> magic;
        if (magic != SIGFM_REVO_MAGIC) {
            throw std::runtime_error{"incompatible legacy SIGFM print format; re-enrollment required"};
        }
        SigfmImgInfo info;
        in >> info.upscale >> info.keypoints >> info.descriptors >> info.ridge_i8;
        if (info.upscale < 1 || info.upscale > 4) {
            throw std::runtime_error{"invalid SIGFM upscale factor"};
        }
        return info;
    }
};

} // namespace bin

SigfmImgInfo* sigfm_copy_info(SigfmImgInfo* info)
{
    if (!info) return nullptr;
    auto* copy = new SigfmImgInfo{};
    copy->keypoints = info->keypoints;
    copy->descriptors = info->descriptors.clone();
    copy->ridge_i8 = info->ridge_i8.clone();
    copy->upscale = info->upscale;
    return copy;
}

int sigfm_keypoints_count(SigfmImgInfo* info)
{
    return info ? static_cast<int>(info->keypoints.size()) : 0;
}

unsigned char* sigfm_serialize_binary(SigfmImgInfo* info, int* outlen)
{
    if (!info || !outlen) return nullptr;
    try {
        bin::stream s;
        s << *info;
        *outlen = static_cast<int>(s.size());
        return s.copy_buffer();
    } catch (...) {
        *outlen = 0;
        return nullptr;
    }
}

SigfmImgInfo* sigfm_deserialize_binary(const unsigned char* bytes, int len)
{
    if (!bytes || len <= 0) return nullptr;
    try {
        bin::stream s{bytes, bytes + len};
        auto info = std::make_unique<SigfmImgInfo>();
        s >> *info;
        return info.release();
    } catch (...) {
        return nullptr;
    }
}

SigfmImgInfo* sigfm_extract(const SigfmPix* pix, int width, int height)
{
    if (!pix || width <= 8 || height <= 8) return nullptr;
    try {
        cv::Mat raw(height, width, CV_8UC1);
        std::memcpy(raw.data, pix, static_cast<size_t>(width) * static_cast<size_t>(height));

        const int32_t upscale = (width * height <= 20000) ? 2 : 1;
        cv::Mat fg_mask = compute_fg_mask(raw);

        // Local contrast normalization (removes baseline drift & dry/heavy pressure shifts)
        cv::Mat f;
        raw.convertTo(f, CV_32F);
        cv::Mat local_mean, local_sq;
        cv::GaussianBlur(f, local_mean, cv::Size(0, 0), 4.5, 4.5, cv::BORDER_REPLICATE);
        cv::Mat diff = f - local_mean;
        cv::GaussianBlur(diff.mul(diff), local_sq, cv::Size(0, 0), 4.5, 4.5, cv::BORDER_REPLICATE);
        cv::Mat local_std;
        cv::sqrt(local_sq + 100.0f, local_std);
        cv::Mat norm_f = diff / local_std;

        // Compact int8 bandpass ridge map (encodes foreground mask via -128 sentinel)
        cv::Mat ridge_f;
        cv::GaussianBlur(norm_f, ridge_f, cv::Size(0, 0), 0.7, 0.7, cv::BORDER_REPLICATE);
        cv::Mat ridge_i8(raw.size(), CV_8SC1);
        for (int y = 0; y < raw.rows; ++y) {
            const float* src = ridge_f.ptr<float>(y);
            const uint8_t* m = fg_mask.ptr<uint8_t>(y);
            int8_t* dst = ridge_i8.ptr<int8_t>(y);
            for (int x = 0; x < raw.cols; ++x) {
                if (!m[x]) {
                    dst[x] = RIDGE_BG_SENTINEL;
                } else {
                    int v = static_cast<int>(std::lround(src[x] * 50.0f));
                    dst[x] = static_cast<int8_t>(std::clamp(v, -127, 127));
                }
            }
        }

        // Enhanced 8-bit image for SIFT extraction
        cv::Mat scaled = norm_f * 58.0f + 128.0f;
        cv::Mat enhanced;
        scaled.convertTo(enhanced, CV_8UC1);
        auto clahe = cv::createCLAHE(2.0, cv::Size(4, 4));
        clahe->apply(enhanced, enhanced);
        enhanced.setTo(128, fg_mask == 0);

        cv::Mat up;
        cv::Mat up_mask;
        if (upscale > 1) {
            cv::resize(enhanced, up, cv::Size(width * upscale, height * upscale), 0, 0, cv::INTER_CUBIC);
            cv::resize(fg_mask, up_mask, up.size(), 0, 0, cv::INTER_NEAREST);
        } else {
            up = enhanced;
            up_mask = fg_mask.clone();
        }
        cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(upscale * 2 + 1, upscale * 2 + 1));
        cv::erode(up_mask, up_mask, k);

        std::vector<cv::KeyPoint> kps;
        cv::Mat descs;
        auto sift = cv::SIFT::create(MAX_KPS, 3, CONTRAST_THRESH, EDGE_THRESH, SIFT_SIGMA);
        sift->detectAndCompute(up, up_mask, kps, descs);
        to_rootsift(descs);

        auto* info = new SigfmImgInfo{std::move(kps), std::move(descs), std::move(ridge_i8), upscale};
        return info;
    } catch (...) {
        return nullptr;
    }
}

int sigfm_match_score(SigfmImgInfo* frame, SigfmImgInfo* enrolled)
{
    if (!frame || !enrolled) return -1;
    try {
        const int n1 = frame->descriptors.rows;
        const int n2 = enrolled->descriptors.rows;
        if (n1 < 8 || n2 < 8) return 0;
        if (frame->descriptors.cols != enrolled->descriptors.cols) return 0;

        const double scale = static_cast<double>(std::max<int32_t>(1, frame->upscale));
        const double reproj_tol = REPROJ_TOL_NAT * scale;
        const double guided_tol = GUIDED_TOL_NAT * scale;
        const float excl2 = static_cast<float>((EXCL_RADIUS_NAT * scale) * (EXCL_RADIUS_NAT * scale));
        const float nms2 = static_cast<float>((NMS_RADIUS_NAT * scale) * (NMS_RADIUS_NAT * scale));

        const int img_w = enrolled->ridge_i8.cols > 0 ? enrolled->ridge_i8.cols : 68;
        const int img_h = enrolled->ridge_i8.rows > 0 ? enrolled->ridge_i8.rows : 118;
        const int min_overlap_px = std::max(600, std::min(900, (img_w * img_h) / 9));

        // All-pairs cosine similarity matrix via single BLAS GEMM (RootSIFT rows are unit L2)
        cv::Mat sim = frame->descriptors * enrolled->descriptors.t();

        // Spatial-exclusion distinctiveness for forward (1->2) and reverse (2->1)
        std::vector<int> best12(n1, -1), best21(n2, -1);
        std::vector<float> d1_12(n1, 2.0f), dimp_12(n1, 2.0f);
        std::vector<float> d1_21(n2, 2.0f), dimp_21(n2, 2.0f);

        for (int i = 0; i < n1; ++i) {
            const float* srow = sim.ptr<float>(i);
            int bj = 0;
            float bsim = -2.0f;
            for (int j = 0; j < n2; ++j) {
                if (srow[j] > bsim) { bsim = srow[j]; bj = j; }
            }
            best12[i] = bj;
            d1_12[i] = std::sqrt(std::max(0.0f, 2.0f - 2.0f * bsim));

            const auto& bp = enrolled->keypoints[bj].pt;
            float imp_sim = -2.0f;
            for (int j = 0; j < n2; ++j) {
                float dx = enrolled->keypoints[j].pt.x - bp.x;
                float dy = enrolled->keypoints[j].pt.y - bp.y;
                if (dx * dx + dy * dy < excl2) continue;
                if (srow[j] > imp_sim) imp_sim = srow[j];
            }
            dimp_12[i] = std::sqrt(std::max(0.0f, 2.0f - 2.0f * imp_sim));
        }

        for (int j = 0; j < n2; ++j) {
            int bi = 0;
            float bsim = -2.0f;
            for (int i = 0; i < n1; ++i) {
                float v = sim.at<float>(i, j);
                if (v > bsim) { bsim = v; bi = i; }
            }
            best21[j] = bi;
            d1_21[j] = std::sqrt(std::max(0.0f, 2.0f - 2.0f * bsim));

            const auto& bp = frame->keypoints[bi].pt;
            float imp_sim = -2.0f;
            for (int i = 0; i < n1; ++i) {
                float dx = frame->keypoints[i].pt.x - bp.x;
                float dy = frame->keypoints[i].pt.y - bp.y;
                if (dx * dx + dy * dy < excl2) continue;
                float v = sim.at<float>(i, j);
                if (v > imp_sim) imp_sim = v;
            }
            dimp_21[j] = std::sqrt(std::max(0.0f, 2.0f - 2.0f * imp_sim));
        }

        std::vector<Cand> cands;
        cands.reserve(180);
        auto try_add = [&](int q, int t, float r) {
            if (r >= INIT_RATIO) return;
            const auto& k1 = frame->keypoints[q];
            const auto& k2 = enrolled->keypoints[t];
            float sr = std::max(k1.size, k2.size) / std::max(0.5f, std::min(k1.size, k2.size));
            if (sr > SCALE_RATIO_MAX) return;
            if (std::abs(wrap_deg(static_cast<double>(k2.angle) - static_cast<double>(k1.angle))) >
                MAX_ROT_DEG + ANGLE_TOL_DEG) {
                return;
            }
            cands.push_back({q, t, k1.pt, k2.pt, k1.angle, k2.angle, r});
        };

        for (int i = 0; i < n1; ++i) {
            try_add(i, best12[i], d1_12[i] / (dimp_12[i] + 1e-6f));
        }
        for (int j = 0; j < n2; ++j) {
            if (best12[best21[j]] != j) {
                try_add(best21[j], j, d1_21[j] / (dimp_21[j] + 1e-6f));
            }
        }
        if (cands.size() < 2) return 0;

        std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
            return a.ratio < b.ratio;
        });
        if (cands.size() > 110) cands.resize(110);

        const double tol2 = reproj_tol * reproj_tol;
        const double max_rot_rad = MAX_ROT_DEG * M_PI / 180.0;

        std::vector<Hyp> hyps;
        hyps.reserve(80);
        std::vector<uint8_t> used1(static_cast<size_t>(n1), 0);
        std::vector<uint8_t> used2(static_cast<size_t>(n2), 0);

        auto consider_hyp = [&](double theta, double tx, double ty) {
            if (std::abs(theta) > max_rot_rad) return;
            const double ct = std::cos(theta);
            const double st = std::sin(theta);
            const double theta_deg = theta * 180.0 / M_PI;
            int inliers = 0;
            double qsum = 0.0;
            std::fill(used1.begin(), used1.end(), 0);
            std::fill(used2.begin(), used2.end(), 0);

            for (const auto& c : cands) {
                double rx = ct * c.p1.x - st * c.p1.y + tx;
                double ry = st * c.p1.x + ct * c.p1.y + ty;
                double dx = rx - c.p2.x;
                double dy = ry - c.p2.y;
                double d2 = dx * dx + dy * dy;
                if (d2 > tol2) continue;
                if (std::abs(wrap_deg(static_cast<double>(c.a2 - c.a1) - theta_deg)) > ANGLE_TOL_DEG) continue;
                if (used1[c.i1] || used2[c.i2]) continue;
                used1[c.i1] = 1;
                used2[c.i2] = 1;
                inliers++;
                qsum += (1.0 - c.ratio) * (1.0 - 0.4 * std::sqrt(d2) / reproj_tol);
            }
            if (inliers < 2) return;

            for (auto& h : hyps) {
                if (std::abs(wrap_deg((h.theta - theta) * 180.0 / M_PI)) < 8.0 &&
                    std::hypot(h.tx - tx, h.ty - ty) < 5.0 * scale) {
                    if (inliers > h.inliers || (inliers == h.inliers && qsum > h.quality)) {
                        h = {theta, tx, ty, inliers, qsum};
                    }
                    return;
                }
            }
            hyps.push_back({theta, tx, ty, inliers, qsum});
        };

        // 1-point rigid pose proposals using SIFT orientation
        const size_t n1p = std::min<size_t>(cands.size(), 60);
        for (size_t i = 0; i < n1p; ++i) {
            const auto& c = cands[i];
            double theta = wrap_deg(static_cast<double>(c.a2) - static_cast<double>(c.a1)) * M_PI / 180.0;
            double ct = std::cos(theta);
            double st = std::sin(theta);
            consider_hyp(theta, c.p2.x - (ct * c.p1.x - st * c.p1.y),
                                c.p2.y - (st * c.p1.x + ct * c.p1.y));
        }

        // 2-point rigid pose proposals
        const size_t n2p = std::min<size_t>(cands.size(), 42);
        for (size_t i = 0; i < n2p; ++i) {
            for (size_t j = i + 1; j < n2p; ++j) {
                if (cands[i].i1 == cands[j].i1 || cands[i].i2 == cands[j].i2) continue;
                double vx1 = cands[j].p1.x - cands[i].p1.x;
                double vy1 = cands[j].p1.y - cands[i].p1.y;
                double vx2 = cands[j].p2.x - cands[i].p2.x;
                double vy2 = cands[j].p2.y - cands[i].p2.y;
                double l1 = std::hypot(vx1, vy1);
                double l2 = std::hypot(vx2, vy2);
                if (l1 < 8.0 * scale || l2 < 8.0 * scale) continue;
                if (std::abs(l1 - l2) / std::max(l1, l2) > 0.08) continue;

                double theta = wrap_deg((std::atan2(vy2, vx2) - std::atan2(vy1, vx1)) * 180.0 / M_PI) * M_PI / 180.0;
                double ct = std::cos(theta);
                double st = std::sin(theta);
                double mx1 = 0.5 * (cands[i].p1.x + cands[j].p1.x);
                double my1 = 0.5 * (cands[i].p1.y + cands[j].p1.y);
                double mx2 = 0.5 * (cands[i].p2.x + cands[j].p2.x);
                double my2 = 0.5 * (cands[i].p2.y + cands[j].p2.y);
                consider_hyp(theta, mx2 - (ct * mx1 - st * my1), my2 - (st * mx1 + ct * my1));
            }
        }

        if (hyps.empty()) return 0;
        std::sort(hyps.begin(), hyps.end(), [](const Hyp& a, const Hyp& b) {
            return a.inliers != b.inliers ? a.inliers > b.inliers : a.quality > b.quality;
        });
        if (static_cast<int>(hyps.size()) > TOP_K_HYPS) hyps.resize(TOP_K_HYPS);

        // Unpack compact ridge maps once for dense verification
        const bool have_ridge = (!frame->ridge_i8.empty() && !enrolled->ridge_i8.empty() &&
                                 frame->ridge_i8.size() == enrolled->ridge_i8.size());
        cv::Mat r1, m1, r2, m2;
        if (have_ridge) {
            unpack_ridge_and_mask(frame->ridge_i8, r1, m1);
            unpack_ridge_and_mask(enrolled->ridge_i8, r2, m2);
        }

        const double gtol2 = guided_tol * guided_tol;
        const double max_x = img_w * scale + 4.0;
        const double max_y = img_h * scale + 4.0;

        auto guided_unique = [&](double theta, double tx, double ty,
                                 double& rtheta, double& rtx, double& rty) -> std::pair<int, double> {
            rtheta = theta;
            rtx = tx;
            rty = ty;
            const double ct = std::cos(theta);
            const double st = std::sin(theta);
            const double theta_deg = theta * 180.0 / M_PI;

            struct GP { int i1, i2; float ratio; };
            std::vector<GP> pairs;
            pairs.reserve(64);

            for (int i = 0; i < n1; ++i) {
                const auto& k1 = frame->keypoints[i];
                double rx = ct * k1.pt.x - st * k1.pt.y + tx;
                double ry = st * k1.pt.x + ct * k1.pt.y + ty;
                if (rx < -4.0 || rx > max_x || ry < -4.0 || ry > max_y) continue;

                const float* srow = sim.ptr<float>(i);
                int best_j = -1;
                float best_d = 2.0f;
                for (int j = 0; j < n2; ++j) {
                    const auto& k2 = enrolled->keypoints[j];
                    double dx = rx - k2.pt.x;
                    double dy = ry - k2.pt.y;
                    if (dx * dx + dy * dy > gtol2) continue;
                    float sr = std::max(k1.size, k2.size) / std::max(0.5f, std::min(k1.size, k2.size));
                    if (sr > SCALE_RATIO_MAX) continue;
                    if (std::abs(wrap_deg(static_cast<double>(k2.angle - k1.angle) - theta_deg)) > ANGLE_TOL_DEG) {
                        continue;
                    }
                    float d = std::sqrt(std::max(0.0f, 2.0f - 2.0f * srow[j]));
                    if (d < best_d) { best_d = d; best_j = j; }
                }
                if (best_j < 0) continue;

                const auto& p2_ref = enrolled->keypoints[best_j].pt;
                float imp12 = -2.0f;
                for (int j = 0; j < n2; ++j) {
                    float dx = enrolled->keypoints[j].pt.x - p2_ref.x;
                    float dy = enrolled->keypoints[j].pt.y - p2_ref.y;
                    if (dx * dx + dy * dy < excl2) continue;
                    if (srow[j] > imp12) imp12 = srow[j];
                }
                float r12 = best_d / (std::sqrt(std::max(0.0f, 2.0f - 2.0f * imp12)) + 1e-6f);

                const auto& p1_ref = k1.pt;
                float imp21 = -2.0f;
                for (int ii = 0; ii < n1; ++ii) {
                    float dx = frame->keypoints[ii].pt.x - p1_ref.x;
                    float dy = frame->keypoints[ii].pt.y - p1_ref.y;
                    if (dx * dx + dy * dy < excl2) continue;
                    float v = sim.at<float>(ii, best_j);
                    if (v > imp21) imp21 = v;
                }
                float r21 = best_d / (std::sqrt(std::max(0.0f, 2.0f - 2.0f * imp21)) + 1e-6f);

                float sym_r = 0.5f * (r12 + r21);
                if (sym_r < GUIDED_RATIO && std::max(r12, r21) < 0.98f) {
                    pairs.push_back({i, best_j, sym_r});
                }
            }

            if (pairs.empty()) return {0, 0.0};
            std::sort(pairs.begin(), pairs.end(), [](const GP& a, const GP& b) {
                return a.ratio < b.ratio;
            });

            std::vector<int> kept;
            std::vector<cv::Point2f> kp1, kp2;
            kept.reserve(pairs.size());
            kp1.reserve(pairs.size());
            kp2.reserve(pairs.size());

            for (size_t k = 0; k < pairs.size(); ++k) {
                const auto& pt1 = frame->keypoints[pairs[k].i1].pt;
                const auto& pt2 = enrolled->keypoints[pairs[k].i2].pt;
                bool close = false;
                for (size_t m = 0; m < kp1.size(); ++m) {
                    float d1 = (pt1.x - kp1[m].x) * (pt1.x - kp1[m].x) + (pt1.y - kp1[m].y) * (pt1.y - kp1[m].y);
                    float d2 = (pt2.x - kp2[m].x) * (pt2.x - kp2[m].x) + (pt2.y - kp2[m].y) * (pt2.y - kp2[m].y);
                    if (d1 < nms2 || d2 < nms2) { close = true; break; }
                }
                if (close) continue;
                kept.push_back(static_cast<int>(k));
                kp1.push_back(pt1);
                kp2.push_back(pt2);
            }

            double w = 0.0;
            for (int idx : kept) {
                double uq = std::max(0.0, (GUIDED_RATIO - pairs[idx].ratio) / GUIDED_RATIO);
                w += 0.35 + 2.5 * uq;
            }

            if (kept.size() >= 3) {
                cv::Point2d c1(0.0, 0.0), c2(0.0, 0.0);
                for (int idx : kept) {
                    c1 += cv::Point2d(frame->keypoints[pairs[idx].i1].pt.x, frame->keypoints[pairs[idx].i1].pt.y);
                    c2 += cv::Point2d(enrolled->keypoints[pairs[idx].i2].pt.x, enrolled->keypoints[pairs[idx].i2].pt.y);
                }
                c1 *= (1.0 / kept.size());
                c2 *= (1.0 / kept.size());
                double sc = 0.0, ss = 0.0;
                for (int idx : kept) {
                    double x1 = frame->keypoints[pairs[idx].i1].pt.x - c1.x;
                    double y1 = frame->keypoints[pairs[idx].i1].pt.y - c1.y;
                    double x2 = enrolled->keypoints[pairs[idx].i2].pt.x - c2.x;
                    double y2 = enrolled->keypoints[pairs[idx].i2].pt.y - c2.y;
                    sc += x1 * x2 + y1 * y2;
                    ss += x1 * y2 - y1 * x2;
                }
                rtheta = std::atan2(ss, sc);
                double rct = std::cos(rtheta);
                double rst = std::sin(rtheta);
                rtx = c2.x - (rct * c1.x - rst * c1.y);
                rty = c2.y - (rst * c1.x + rct * c1.y);
            }
            return {static_cast<int>(kept.size()), w};
        };

        double best_score = 0.0;
        for (const auto& h : hyps) {
            double rt = h.theta, rx = h.tx, ry = h.ty;
            auto [uc, uw] = guided_unique(h.theta, h.tx, h.ty, rt, rx, ry);
            if (uc >= 3) {
                double rt2 = rt, rx2 = rx, ry2 = ry;
                auto [uc2, uw2] = guided_unique(rt, rx, ry, rt2, rx2, ry2);
                if (uw2 >= uw) {
                    uc = uc2;
                    uw = uw2;
                    rt = rt2;
                    rx = rx2;
                    ry = ry2;
                }
            }
            if (uc < 2) continue;

            double score = 0.0;
            if (have_ridge) {
                PoseNcc pn = eval_ncc_with_sharpness(r1, m1, r2, m2, rt, rx / scale, ry / scale, min_overlap_px);
                if (pn.overlap_px >= min_overlap_px && pn.ncc > 0.15) {
                    double ridge_conf = 0.5 * std::max(0.0, pn.ncc) + 1.5 * pn.sharpness;
                    score = uw * (0.25 + 2.0 * ridge_conf) * 10.0;
                    if (pn.ncc > 0.72 && pn.sharpness > 0.10 && uc >= 2) {
                        score += (pn.ncc - 0.70) * 350.0;
                    }
                } else {
                    score = uw * 2.0;
                }
            } else {
                score = uw * 10.0;
            }

            if (score > best_score) {
                best_score = score;
            }
        }

        return static_cast<int>(std::lround(best_score));
    } catch (...) {
        return -1;
    }
}

void sigfm_free_info(SigfmImgInfo* info)
{
    delete info;
}
