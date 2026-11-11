/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE (Titan 17x) control algorithm interface
 */

#pragma once

#include <libipa/algorithm.h>

#include "module.h"

namespace libcamera {

namespace ipa::qcom_ife {

class Algorithm : public libcamera::ipa::Algorithm<Module>
{
};

} /* namespace ipa::qcom_ife */

} /* namespace libcamera */
