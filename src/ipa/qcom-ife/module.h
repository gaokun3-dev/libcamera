/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE (Titan 17x) IPA Module
 */

#pragma once

#include <linux/media/qcom/ife17x-config.h>

#include <libcamera/ipa/qcom-ife_ipa_interface.h>

#include <libipa/module.h>

#include "ipa_context.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife {

using Module = ipa::Module<IPAContext, IPAFrameContext, IPACameraSensorInfo,
			   QcomIfeParams, ife17x_stats_buffer>;

} /* namespace ipa::qcom_ife */

} /* namespace libcamera */
