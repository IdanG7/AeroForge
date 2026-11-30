// Turns a single-target ground truth file into the people format: the target becomes person
// 1 (and the owner) on the frames where it is visible, and nobody on the frames where it is
// absent. Used by the smoke tests so one fixture serves both scoring paths.
// Usage: af_make_people_truth <single-target.jsonl> <people.jsonl>

#include "aeroforge/evaluation.hpp"

#include <cstdio>
#include <exception>

int main(int argc, char** argv)
{
  if (argc != 3)
  {
    std::fprintf(stderr, "usage: %s <single-target.jsonl> <people.jsonl>\n", argv[0]);
    return 2;
  }
  try
  {
    af::PeopleTruthMap people;
    for (const auto& [index, truth] : af::load_ground_truth(argv[1]))
    {
      if (truth.absent)
      {
        people[index] = af::PeopleTruth();
      }
      else
      {
        af::set_person_box(people, 1, index, truth.box);
        people[index].owner = 1;
      }
    }
    af::save_people_truth(people, argv[2]);
    std::printf("wrote %zu frames to %s\n", people.size(), argv[2]);
    return 0;
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
