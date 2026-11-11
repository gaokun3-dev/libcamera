/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE bad pixel and bad cluster correction
 */

#pragma once

#include <stdint.h>

#include "algorithm.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class Bpc : public Algorithm
{
public:
	Bpc() = default;
	~Bpc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     QcomIfeParams *params) override;

private:
	uint8_t fmax_;
	uint8_t fmin_;
	uint16_t bpcOffset_;
	uint16_t bccOffset_;
	uint16_t threshold_;
	uint16_t blackLevel_;
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
