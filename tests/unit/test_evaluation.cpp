#include "aeroforge/evaluation.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace
{

af::GroundTruth present(float x, float y, float w = 40.0f, float h = 40.0f)
{
  af::GroundTruth gt;
  gt.box = cv::Rect2f(x, y, w, h);
  return gt;
}

af::GroundTruth absent()
{
  af::GroundTruth gt;
  gt.absent = true;
  return gt;
}

af::Detection detection(int x, int y, int w = 40, int h = 40)
{
  af::Detection d;
  d.bbox = cv::Rect(x, y, w, h);
  d.centroid = cv::Point2f(x + w / 2.0f, y + h / 2.0f);
  return d;
}

std::string write_temp(const char* name, const std::string& text)
{
  const auto dir = std::filesystem::temp_directory_path() / "aeroforge_tests";
  std::filesystem::create_directories(dir);
  const auto path = dir / name;
  std::ofstream out(path, std::ios::trunc);
  out << text;
  return path.string();
}

} // namespace

TEST_CASE("A perfect track scores full overlap and no errors", "[evaluation]")
{
  af::TrackingEvaluator eval;
  for (int i = 0; i < 10; ++i)
  {
    const af::Detection d = detection(100 + i, 50);
    eval.add(present(100.0f + i, 50.0f), &d);
  }
  const af::TrackingScore s = eval.score();
  REQUIRE(s.frames_scored == 10);
  REQUIRE(s.frames_present == 10);
  REQUIRE(s.tracked_fraction == Approx(1.0));
  REQUIRE(s.mean_iou == Approx(1.0));
  REQUIRE(s.precision_20px == Approx(1.0));
  REQUIRE(s.mean_center_error_px == Approx(0.0).margin(1e-9));
  REQUIRE(s.losses == 0);
  // 21 thresholds from 0 to 1; overlap 1.0 exceeds all but the last
  REQUIRE(s.success_auc == Approx(20.0 / 21.0));
}

TEST_CASE("Overlap, centre error and precision are measured per frame", "[evaluation]")
{
  af::TrackingEvaluator eval;
  // Half-overlapping box: intersection 20x40, union 60x40 => IoU 1/3, centre off by 20 px
  const af::Detection half = detection(120, 50);
  eval.add(present(100, 50), &half);
  // Far away: no overlap, counts as not tracked
  const af::Detection far = detection(400, 300);
  eval.add(present(100, 50), &far);
  // Nothing reported
  eval.add(present(100, 50), nullptr);
  // Close: off by 30 px horizontally, still overlapping
  const af::Detection off = detection(130, 50);
  eval.add(present(100, 50), &off);

  const af::TrackingScore s = eval.score();
  REQUIRE(s.frames_present == 4);
  REQUIRE(s.tracked_fraction == Approx(0.5));
  REQUIRE(s.mean_iou == Approx((1.0 / 3.0 + 0.0 + 0.0 + 10.0 / 70.0) / 4.0));
  REQUIRE(s.precision_20px == Approx(0.25));
  REQUIRE(s.mean_center_error_px == Approx(25.0));
  REQUIRE(s.p95_center_error_px == Approx(30.0));
}

TEST_CASE("Losses and false reports are counted", "[evaluation]")
{
  af::TrackingEvaluator eval;
  const af::Detection on = detection(100, 50);

  eval.add(present(100, 50), &on);
  eval.add(present(100, 50), nullptr); // loss 1
  eval.add(present(100, 50), nullptr); // still lost: not counted again
  eval.add(present(100, 50), &on);     // re-acquired
  eval.add(absent(), nullptr);         // target left: not a loss
  eval.add(absent(), &on);             // reported something that is not there
  eval.add(present(100, 50), &on);
  eval.add(present(100, 50), nullptr); // loss 2

  const af::TrackingScore s = eval.score();
  REQUIRE(s.frames_scored == 8);
  REQUIRE(s.frames_present == 6);
  REQUIRE(s.frames_absent == 2);
  REQUIRE(s.losses == 2);
  REQUIRE(s.false_when_absent == 1);
  REQUIRE_THAT(s.json(), ContainsSubstring("\"losses\": 2"));
}

TEST_CASE("An empty evaluation scores zero without dividing by zero", "[evaluation]")
{
  const af::TrackingScore s = af::TrackingEvaluator().score();
  REQUIRE(s.frames_scored == 0);
  REQUIRE(s.success_auc == 0.0);
  REQUIRE(s.mean_center_error_px == 0.0);
}

TEST_CASE("Ground truth files are parsed and validated", "[evaluation]")
{
  SECTION("valid file")
  {
    const auto truth = af::load_ground_truth(write_temp(
        "gt_valid.jsonl", "{\"index\": 0, \"box\": [10, 20, 30, 40]}\n\n{\"index\": 7, \"absent\": true}\n"));
    REQUIRE(truth.size() == 2);
    REQUIRE_FALSE(truth.at(0).absent);
    REQUIRE(truth.at(0).box.width == Approx(30.0f));
    REQUIRE(truth.at(7).absent);
  }

  SECTION("missing file")
  {
    REQUIRE_THROWS_WITH(af::load_ground_truth("no_such_ground_truth.jsonl"),
                        ContainsSubstring("cannot open"));
  }

  SECTION("malformed line names the line")
  {
    REQUIRE_THROWS_WITH(af::load_ground_truth(write_temp(
                            "gt_bad.jsonl", "{\"index\": 0, \"box\": [1, 2, 3, 4]}\n{\"index\": 1}\n")),
                        ContainsSubstring("line 2"));
  }

  SECTION("empty box is rejected")
  {
    REQUIRE_THROWS_AS(
        af::load_ground_truth(write_temp("gt_empty_box.jsonl", "{\"index\": 0, \"box\": [1, 2, 0, 4]}\n")),
        std::runtime_error);
  }

  SECTION("file without annotations")
  {
    REQUIRE_THROWS_WITH(af::load_ground_truth(write_temp("gt_empty.jsonl", "\n")),
                        ContainsSubstring("no annotated frames"));
  }
}
