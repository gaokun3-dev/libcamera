/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas on Board Oy
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE auto white balance algorithm
 */

#pragma once

#include <libcamera/controls.h>

#include "libcamera/internal/value_node.h"

#include "libipa/awb.h"
#include "libipa/fixedpoint.h"

#include "algorithm.h"
#include "ipa_context.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class QcomIfeAwbStats;

class Awb : public Algorithm
{
public:
	~Awb() = default;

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
	QcomIfeAwbStats calculateRgbMeans(const ife17x_stats_buffer *stats, bool dualIfe) const;

	/* The white balance gains are unsigned Q5.7, at most 4095 */
	AwbAlgorithm<UQ<5, 7>> awbAlgo_;
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
