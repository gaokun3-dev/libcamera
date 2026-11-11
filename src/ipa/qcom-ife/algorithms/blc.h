/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE black level subtraction
 */

#pragma once

#include <optional>
#include <stdint.h>

#include "algorithm.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class BlackLevel : public Algorithm
{
public:
	BlackLevel() = default;
	~BlackLevel() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     QcomIfeParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const ife17x_stats_buffer *stats,
		     ControlList &metadata) override;

private:
	/* Black levels in 16 bit units */
	std::optional<uint16_t> tuningLevel_;
	std::optional<uint16_t> level_;
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
