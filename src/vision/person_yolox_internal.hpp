#pragma once

// Internals of the person detector (detector_person_yolox.cpp), declared here only so that
// tests can check the geometry and the decoding without the model file.

#include <opencv2/core.hpp>
#include <vector>

namespace af::person_yolox
{

// Where a frame sits in the square network input: scaled by `scale` (aspect ratio kept),
// placed at the top-left corner as in the OpenCV Zoo demo, the rest filled with 114.
struct Letterbox
{
  double scale{1.0};
  cv::Size resized; // size of the scaled frame inside the input
};

// `frame` must have positive sides and `input_size` must be positive.
Letterbox letterbox_geometry(cv::Size frame, int input_size);

// Maps a box from network-input pixels back to frame pixels and clips it to the frame.
// Returns an empty rectangle when no part of the box lies inside the frame.
cv::Rect to_frame(const cv::Rect2d& box_in_input, const Letterbox& letterbox, cv::Size frame);

struct Candidate
{
  cv::Rect2d box; // network-input pixels
  float score{0.0f};
};

// Decodes the raw YOLOX output, a rows x (5 + classes) CV_32F matrix whose rows run over
// the stride-8 grid, then stride 16, then stride 32, each row by row. Keeps person rows
// (class 0) whose score, objectness x class score, is at least `score_threshold`. A row
// with a non-finite value or a score outside [0, 1] is skipped and counted in `rejected`.
// Throws std::invalid_argument if the matrix does not match `input_size`.
std::vector<Candidate> decode_person_rows(const cv::Mat& rows, int input_size, float score_threshold,
                                          int& rejected);

} // namespace af::person_yolox
