/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE phase detection pixel correction
 */

#pragma once

#include <array>
#include <stdint.h>

#include "algorithm.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class Pdpc : public Algorithm
{
public:
	Pdpc() = default;
	~Pdpc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     QcomIfeParams *params) override;

private:
	uint8_t fmax_ = 80;
	uint8_t fmin_ = 32;
	uint16_t offset_ = 128;
	uint16_t t2Offset_ = 128;

	bool active_ = false;
	std::array<uint32_t, IFE17X_PDPC_MASK_ROWS> mask_{};
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
