// Person detector (YOLOX through OpenCV dnn).
//
// Not implemented yet: this file is the placeholder for milestone B2 of
// plans/stage-b-perception.md. Configuring type `person_yolox` fails with a clear message.

#include "aeroforge/modules.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<IDetector> make_person_yolox_detector(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B2)");
}

} // namespace af
