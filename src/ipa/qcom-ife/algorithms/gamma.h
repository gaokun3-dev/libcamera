/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE gamma curves
 */

#pragma once

#include "algorithm.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class Gamma : public Algorithm
{
public:
	Gamma() = default;
	~Gamma() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     QcomIfeParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const ife17x_stats_buffer *stats,
		     ControlList &metadata) override;

private:
	double defaultGamma_ = 0.0;
	/* Gamma value of the curves last written to a parameters buffer */
	double appliedGamma_ = 0.0;
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
