#pragma once

// Drawing what LiveTeach says onto an image (B9.7): large text with a dark outline on a
// translucent backing, so that it reads on any background from 2 to 3 m away, and every size
// scales with the height of the image. No window: it draws onto a cv::Mat, which the app then
// shows, so it can be tested without a display.

#include "taught_live.hpp"

#include <opencv2/core.hpp>

namespace tc::taught
{

// Where the overlay draws, for an image of `size`. Everything it draws is inside one of these,
// and nothing outside them is touched. The right half of the image is left to the camera view,
// except for the countdown and the progress bar in the middle.
struct OverlayLayout
{
  cv::Rect header;   // top left: the state and "k of K kept"
  cv::Rect status;   // below it: owner tag, arms, frame rate
  cv::Rect centre;   // the countdown number, or HOLD
  cv::Rect progress; // the bar under the centre during a capture
  cv::Rect verdict;  // bottom left, above the keys: last result, notice, verdict and reasons
  cv::Rect keys;     // the bottom line: what each key does
};

OverlayLayout overlay_layout(const cv::Size& size);

// Draws `view` onto `image` (8 bits per channel, 1, 3 or 4 channels, in place). Does nothing for an
// empty image or another type, and never throws for any size or any text, however long: text that
// does not fit its place is made smaller down to a limit and then cut with "...". A text that is
// not ASCII is drawn with '?' for the characters the font does not have.
void draw_teach_overlay(cv::Mat& image, const TeachView& view);

} // namespace tc::taught
