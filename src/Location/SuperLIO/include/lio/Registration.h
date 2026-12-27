#pragma once
// Reference-map registration types and selectable coarse registration.
// Fine registration is provided by the independent rpgo library.
#include "rpgo/core/Registration.hpp"
namespace super_lio_slam {
using rpgo::refineRegister;
using rpgo::registerSubmaps;
using rpgo::RegistrationCloud;
using rpgo::RegistrationResult;
using rpgo::RegistrationSettings;
using rpgo::validRigidTransform;
} // namespace super_lio_slam
